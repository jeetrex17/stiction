"""Do any drawn parts cut into each other when everything moves as planned?
Run:  Blender -b --factory-startup -P cell/clearance.py            the simple transfer, a pose every 10 mm
      Blender -b --factory-startup -P cell/clearance.py -- job     the full job, a pose every 15 mm of fork, 3 degrees of table or 5 of lid
      Blender -b --factory-startup -P cell/clearance.py -- trip    the drive from the rack, until the fork reaches the first box
It finds crossing surfaces, not a part fully inside another. Parts that never move are not checked against each other."""
import itertools
import os
import sys
import bpy
import numpy as np
from mathutils import Matrix
from mathutils.bvhtree import BVHTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm
import layout as L
import looks
from scene import Cell, shift
from motion import Transfer          # parts.py has put the main folder on the path
from job import Job, SHELF, TARGETS
from trip import Trip

MODE = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else "transfer"
JOB, TRIP = MODE != "transfer", MODE == "trip"
LINKS = ["arm_" + n for n in arm.MESHES]
CASSETTES = [f"cassette_{n}" for n in range(4)] if JOB else ["cassette"]
QUARTER = np.pi / 2
LIFT = 0.0005                        # see RESTS

# Exemptions: everything that touches on purpose.
# 1. Never checked: neighbouring arm links, bolted joints, and robot parts that sit on each other
TOUCH = [*zip(LINKS, LINKS[1:]), ("arm_wrist3", "mount"), ("mount", "fork"),
         ("housing", "turntable"), ("turntable", "pedestal"), ("pedestal", "opener"), ("base", "housing"), ("pedestal", "arm_base"),
         ("base", "room"),              # the wheels on the floor
         *[("turntable", f"lotbox_base_{k}") for k in range(4)],
         *[(f"lotbox_base_{k}", f"lotbox_lid_{k}") for k in range(4)]]
# 2. A cassette resting on its support. Checked with the cassette raised by LIFT, so only the flat contact is forgiven.
#    Cassette n starts in box -n: the table turns the other way round the boxes.
RESTS = [(c, s) for c in CASSETTES for s in ("fork", "stands")]
RESTS += [(c, f"lotbox_base_{-n % 4}") for n, c in enumerate(CASSETTES) if JOB]
# 3. The opener holds the lid of the box facing the stands, while the table is square (see opener_holds)
TOUCH, RESTS = {frozenset(p) for p in TOUCH}, {frozenset(p) for p in RESTS}


def opener_holds(angle):
    quarters = angle / QUARTER
    return frozenset(("opener", f"lotbox_lid_{-round(quarters) % 4}")) if abs(quarters - round(quarters)) < .01 else None


def transfer_poses():
    """(time, fork xyz, table angle, lid angle in degrees, pose of each cassette, robot's x, y and turn)"""
    move = Transfer("trapezoid", .5, .8)
    held = move.window("lift")[0], move.window("lower")[1]
    last = None
    for t in np.arange(0, move.duration, .002):
        y, z = move.fork(t)
        if last is not None and np.linalg.norm(last - [y, z]) < .01:
            continue
        last = np.array([y, z])
        cassette = shift(0, y, max(z, 0)) if held[0] <= t <= held[1] else shift(0, 0 if t < held[0] else .5, 0)
        yield t, (0, y, z), 0, 0, [cassette], looks.PARKED


def job_poses():
    trip = Trip()
    job, end = (trip.job, trip.job.lifts[0]) if TRIP else (Job(1.5), None)
    times = np.r_[np.arange(0, end or job.t, .002), end or job.t]
    bases = trip.drive.base(times) if TRIP else np.tile(looks.PARKED, (len(times), 1))
    forks, angles, lids = job.fork(times), job.table(times), L.LID_OPEN * job.open(times)
    # A cassette rides with the fork from the moment the fork reaches its bars until it stands again
    carried = []
    for start, end in job.carries * (not TRIP):
        lift = times[(times < start) & (forks[:, 2] < SHELF)][-1]
        down = times[(times > end) & (forks[:, 2] <= 0)][0]
        carried.append((lift, down))
    post = Matrix.Translation((*L.ROBOT[:2], L.FLOOR + L.TABLE_Z))

    def cassette(n, t, fork, angle):
        if n < len(carried) and t > carried[n][0]:
            if t <= carried[n][1]:
                return shift(fork[0], fork[1], max(fork[2], SHELF if t < job.carries[n][0] else 0))
            return shift(0, TARGETS[n], 0)
        box = Matrix.Translation((-L.BOX_OUT, -L.BOX_SIDE, SHELF - L.FLOOR - L.TABLE_Z))
        return post @ Matrix.Rotation(angle - n * QUARTER, 4, "Z") @ box

    last = None
    for i, t in enumerate(times):
        fork, angle, lid, base = forks[i], angles[i], lids[i], bases[i]
        if (last is not None and i < len(times) - 1 and np.linalg.norm(fork - last[0]) < .012
                and abs(angle - last[1]) < np.radians(2.5) and abs(lid - last[2]) < 4.5
                and np.linalg.norm(base[:2] - last[3][:2]) < .03 and abs(base[2] - last[3][2]) < np.radians(2.5)):
            continue
        last = fork, angle, lid, base
        yield t, fork, angle, lid, [cassette(n, t, fork, angle) for n in range(4)], base


c = Cell()
if JOB:
    one = c.o.pop("cassette")
    for name in CASSETTES:
        c.o[name] = one.copy()
        bpy.context.scene.collection.objects.link(c.o[name])

local = {n: (np.array([v.co for v in o.data.vertices]), [tuple(p.vertices) for p in o.data.polygons]) for n, o in c.o.items()}


def tree(name, up=0):
    verts, faces = local[name]
    M = np.array(c.o[name].matrix_world)
    return BVHTree.FromPolygons((verts @ M[:3, :3].T + M[:3, 3] + [0, 0, up]).tolist(), faces)


moving = LINKS[1:] + ["fork", "mount"] + CASSETTES
if TRIP:
    moving += ["arm_base", "base", "housing", "pedestal"]
if JOB:
    moving += ["turntable", "opener"] + [f"lotbox_{p}_{k}" for p in ("base", "lid") for k in range(4)]
pairs = [(a, b) for a, b in itertools.combinations(c.o, 2) if frozenset((a, b)) not in TOUCH and (a in moving or b in moving)]
trees, raised, poses, overlap, hits, home, count = {}, {}, {}, {}, {}, {}, 0
for t, fork, angle, lid, cassettes, base in (job_poses() if JOB else transfer_poses()):
    count += 1
    x, y, z = fork
    assert c.fork(y, z, x) < 1e-6, f"arm cannot reach {np.round(fork, 3)} at {t:.2f} s"
    for name, M in zip(CASSETTES, cassettes):
        c.o[name].matrix_world = M
    if JOB:
        for name, _, T in looks.static(lid_open=lid, turn=angle):
            name = name.removeprefix("look_")
            if name in moving:
                c.o[name].matrix_world = Matrix(T.tolist())
    if TRIP:                                             # everything so far was placed for the parked robot: move it along
        drive = Matrix((looks.robot_pose(base) @ np.linalg.inv(looks.robot_pose())).tolist())
        for name in [n for n in moving if n in c.o]:
            if name not in ("arm_base", "base", "housing", "pedestal"):
                c.o[name].matrix_world = drive @ c.o[name].matrix_world
            else:
                c.o[name].matrix_world = drive @ home.setdefault(name, c.o[name].matrix_world.copy())
    moved = set()
    for name, o in c.o.items():
        now = np.array(o.matrix_world)
        if name not in poses or not np.allclose(now, poses[name], rtol=0, atol=1e-7):
            poses[name] = now
            moved.add(name)
            trees[name] = tree(name)
            if name in CASSETTES:
                raised[name] = tree(name, LIFT)
    for a, b in pairs:
        if a in moved or b in moved:
            pair = frozenset((a, b))
            A, B = (raised.get(a, trees[a]), raised.get(b, trees[b])) if pair in RESTS else (trees[a], trees[b])
            overlap[a, b] = bool(A.overlap(B))
        if overlap[a, b] and frozenset((a, b)) != opener_holds(angle):
            hits.setdefault(f"{a} / {b}", []).append(round(float(t), 2))
print(f"CLEAR {count} poses, {len(pairs)} pairs, overlaps:", {k: (v[0], v[-1]) for k, v in hits.items()} or "none")
