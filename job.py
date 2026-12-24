"""The whole job: the robot unloads two of its four cassettes onto the two stands.

For each one: reach into the box, lift the cassette out, carry it over, set it down, then turn the
table to bring the next box round. Nothing is clamped: friction, the box walls and the back of the fork are all that hold a cassette.

  python job.py                    carry gently (peak acceleration 1.5 m/s^2)
  python job.py --accel 3          carry harder
  python job.py --other 2          speed up all the other moves instead
"""
import argparse
import json
import os
import tempfile
import time
import numpy as np
import design as d
import robot
from cell import layout as L
from motion import Profile
from score import judge, landing, ride, rotation

QUINTIC = 5.7735                     # peak acceleration of a quintic move is this times distance / time^2
TOUCH = 0.15                         # peak acceleration for picking up and setting down
BELOW, CLEAR, OUT = -0.010, 0.020, 0.270      # fork under the bars, just lifted, pulled back
BACK = 0.100                         # pull a lifted cassette back this far, out from under the open lid
TRAVEL = 0.290                       # cassette height that clears the box walls
TURN_TIME, LID_TIME = 3.0, 1.0       # a quarter turn of the table, opening or closing a lid
STOW = (-0.12, 0.400)                # y from the box centre, and height: fork parked above the closed box while driving
BOX = np.array([L.ROBOT[0] - L.BOX_OUT, L.ROBOT[1] - L.BOX_SIDE])          # centre of the box facing the stands
SHELF = L.FLOOR + L.TABLE_Z + L.HOLDER + L.BOX_FLOOR                       # height of a cassette in its box
TARGETS = [d.STROKE, 0.0]            # y of the stand for each cassette, far one first


class Job:
    """A list of straight fork moves and table turns, one after another."""
    def __init__(self, accel=1.5, other=0.8, turn_time=TURN_TIME, begin=0.0, stowed=False):
        """accel: peak acceleration of the sideways carry. other: of empty and up-and-down moves.
        stowed: start with the fork above the box, as it is while the robot drives."""
        self.other, self.turn_time, self.steps, self.t = other, turn_time, [], begin
        self.at = np.array([*(BOX + [0, STOW[0]]), STOW[1]] if stowed else [*(BOX - [0, OUT]), TRAVEL])
        self.first, self.carries, self.turns, self.lids = self.at, [], [], []
        self.enters, self.lifts, self.leaves = [], [], []          # for each cassette: when the fork moves in under it,
                                                                   # starts to lift, and is clear of it again
        self.wait(0.5)
        if stowed:
            self.move(y=BOX[1] - OUT)
            self.move(z=TRAVEL)
        self.lid(1)
        for n, y in enumerate(TARGETS):
            self.move(z=SHELF + BELOW)
            self.enters.append(self.t)
            self.move(y=BOX[1])
            self.lifts.append(self.t)
            self.move(z=SHELF + CLEAR, accel=TOUCH)
            self.move(z=TRAVEL)
            self.wait(0.2)
            start = self.t
            self.move(y=BOX[1] - BACK)
            self.move(x=0, accel=accel)
            self.move(y=y, accel=accel)
            self.wait(0.4)
            self.carries.append((start, self.t))
            self.move(z=CLEAR)
            self.move(z=BELOW, accel=TOUCH)
            self.wait(0.2)
            self.move(y=y - OUT)
            self.leaves.append(self.t)
            self.move(z=TRAVEL)
            self.move(y=BOX[1] - OUT)
            self.move(x=BOX[0])
            if n < len(TARGETS) - 1:
                self.lid(-1)
                self.turn()
                self.lid(1)
        self.wait(0.5)

    def wait(self, seconds):
        self.t += seconds

    def move(self, accel=None, **to):
        (axis, goal), = to.items()
        i = "xyz".index(axis)
        distance = goal - self.at[i]
        if abs(distance) < 1e-9:
            return
        seconds = np.sqrt(QUINTIC * abs(distance) / (accel or self.other))
        self.steps.append((i, Profile("quintic", distance, seconds), self.t))
        self.at = self.at + distance * np.eye(3)[i]
        self.t += seconds

    def turn(self):
        self.turns.append((Profile("quintic", np.pi / 2, self.turn_time), self.t))
        self.t += self.turn_time

    def lid(self, way):
        """Open (1) or close (-1) the lid of the box facing the stands."""
        self.lids.append((Profile("quintic", way, LID_TIME), self.t))
        self.t += LID_TIME

    def fork(self, t):
        """Planned fork position at each time in t."""
        out = np.tile(self.first, (len(t), 1))
        for i, move, start in self.steps:
            out[:, i] += move.position(np.clip(t - start, 0, move.time))
        return out

    def table(self, t):
        """Planned table angle in radians."""
        return sum(move.position(np.clip(t - start, 0, move.time)) for move, start in self.turns)

    def open(self, t):
        """How far that lid is open, from 0 to 1."""
        return sum(move.position(np.clip(t - start, 0, move.time)) for move, start in self.lids)


def table_parts():
    """The turntable as a simulator link: a disc with four open boxes. Their lids are only in the pictures."""
    def box(name, c, s, k):
        turn = k * np.pi / 2
        x, y = np.cos(turn) * c[0] - np.sin(turn) * c[1], np.sin(turn) * c[0] + np.cos(turn) * c[1]
        shape = f'<origin xyz="{x} {y} {c[2]}" rpy="0 0 {turn}"/><geometry><box size="{s[0]} {s[1]} {s[2]}"/></geometry>'
        return f'<collision name="{name}_{k}">{shape}</collision>'

    (w, l), wall, high = L.BOX_BOTTOM, 0.004, 0.060
    shapes = ""
    for k in range(4):
        x, y, z = -L.BOX_OUT, -L.BOX_SIDE, L.HOLDER
        shapes += box("floor", (x, y, z + L.BOX_FLOOR / 2), (w, l, L.BOX_FLOOR), k)
        for s in (-1, 1):
            shapes += box(f"side{s}", (x + s * (w - wall) / 2, y, z + high / 2), (wall, l, high), k)
            shapes += box(f"end{s}", (x, y + s * (l - wall) / 2, z + high / 2), (w, wall, high), k)
    return ('<link name="table"><inertial><mass value="20"/>'
            f'<inertia ixx="1" iyy="1" izz="{TABLE_INERTIA}" ixy="0" ixz="0" iyz="0"/></inertial>{shapes}</link>'
            '<joint name="turn" type="revolute"><parent link="post"/><child link="table"/><axis xyz="0 0 1"/>'
            '<limit lower="-10" upper="10" effort="1000" velocity="10"/></joint>')


TABLE_INERTIA = 2.0                  # kg m^2, estimate. The motor also allows for the three cassettes on board during the turn:
LOADED_INERTIA = TABLE_INERTIA + 3 * (d.MASS * (L.BOX_OUT**2 + L.BOX_SIDE**2) + d.box_inertia(d.MASS, d.BODY)[2])


def run(job, mu=d.FRICTION, dt=0.0005, shake_hz=d.SHAKE_HZ, damping=d.DAMPING):
    """Returns times, fork poses, joint angles, table angle and the pose of every cassette."""
    import genesis as gs
    from run_arm import Arm, fork_pose, where
    from run_genesis import start, add_stands, add_cassette
    scene, grip = start(mu, dt)
    add_stands(scene, grip)
    file = f"{tempfile.mkdtemp()}/table.urdf"
    open(file, "w").write(f'<robot name="table"><link name="post"/>{table_parts()}</robot>')
    centre = np.array([*L.ROBOT[:2], L.FLOOR + L.TABLE_Z])
    table = scene.add_entity(gs.morphs.URDF(file=file, pos=centre, fixed=True), material=grip())
    cassettes = [add_cassette(scene, grip) for _ in range(4)]
    ur = Arm(scene, grip)
    scene.build()

    t = np.arange(round(job.t / dt) + 2) * dt
    ur.ready(job.fork(t), dt, shake_hz, damping)
    angle = job.table(t)
    spin = np.gradient(angle, dt)
    push = np.gradient(spin, dt)
    # Table turns the other way round the boxes: after a quarter turn, box 1 faces the stands
    for k, c in enumerate(cassettes):
        c.set_pos(centre + turned(-k * np.pi / 2) @ [-L.BOX_OUT, -L.BOX_SIDE, SHELF - centre[2]])
        c.set_quat(np.array([np.cos(k * np.pi / 4), 0, 0, -np.sin(k * np.pi / 4)]))
    table.set_dofs_armature(np.zeros(1))
    log = []
    for k in range(1, len(t) - 1):
        ur.step(k)
        now, speed = table.get_dofs_position().cpu().numpy(), table.get_dofs_velocity().cpu().numpy()
        table.control_dofs_force(LOADED_INERTIA * (push[k] + 60**2 * (angle[k] - now) + 2 * 60 * (spin[k] - speed)))
        scene.step()
        if k % round(0.002 / dt) == 0:                 # keep every 2 ms
            q = ur.angles()
            fork = fork_pose(q)
            log.append([t[k], *fork[:3, 3], *fork[:3, :3].ravel(), *q, float(table.get_dofs_position()[0]),
                        *[v for c in cassettes for v in where(c)], *ur.torque, ur.over])
    return np.array(log)


def turned(a):
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])


SHIFTED = 1.0, 0.5                   # a waiting cassette counts as shifted beyond this many mm or degrees


def in_box(log, n):
    """Where cassette n is, seen from its place in its box: x, y, z in mm, its turn about z and its whole turn in degrees."""
    c = log[:, 20 + 7 * n:27 + 7 * n]
    base = log[:, 55:58] if log.shape[1] > 55 else np.array([[*L.ROBOT[:2], 0]])       # x, y and turn of the robot
    a = log[:, 19] + base[:, 2] - n * np.pi / 2
    cos, sin, none = np.cos(a), np.sin(a), 0 * a
    box = np.array([[cos, -sin, none], [sin, cos, none], [none, none, none + 1]]).transpose(2, 0, 1)
    place = (np.c_[c[:, :2] - base[:, :2], c[:, 2]][:, None] @ box)[:, 0] - [-L.BOX_OUT, -L.BOX_SIDE, SHELF]
    R = box.transpose(0, 2, 1) @ rotation(c[:, 3:])
    whole = np.arccos(np.clip((np.trace(R, axis1=1, axis2=2) - 1) / 2, -1, 1))
    return place * 1000, np.degrees(np.arctan2(R[:, 1, 0], R[:, 0, 0])), np.degrees(whole)


def score(log, job):
    """Judge both moved cassettes, each on its own. Then say, for all four, how they stood in their boxes.
    If the arm stopped, only the cassette it was busy with and the ones after it are affected."""
    if not np.isfinite(log).all():
        return dict(outcome="invalid", cassettes=[], boxes=[], shifted=[], waiting_shift_mm=float("nan"))
    t, F, over = log[:, 0], log[:, 4:13].reshape(-1, 3, 3), log[:, 54] > 0
    stopped = t[over.argmax()] if over.any() else np.inf
    moved, boxes = [], []
    for n in range(4):
        c = log[:, 20 + 7 * n:27 + 7 * n]
        place, yaw, turn = in_box(log, n)
        waiting = t < job.enters[n] if n < len(TARGETS) and stopped >= job.enters[n] else t > 0
        far = np.linalg.norm(place, axis=1)
        i = np.flatnonzero(waiting)[-1]                  # the last moment before the fork reaches for it
        boxes.append(dict(zip(("x_mm", "y_mm", "z_mm"), place[i]), turn_deg=yaw[i],
                          most_mm=far[waiting].max(), most_deg=turn[waiting].max()))
        if n >= len(TARGETS):
            continue
        if stopped < job.enters[n]:
            moved.append(dict(outcome="not reached"))
            continue
        ridden = ride(t[i:], c[i:], log[i:, 1:4], F[i:], SHELF)
        lifted = i + ridden.pop("on").start if ridden else min(np.searchsorted(t, stopped), len(t) - 1)
        push = dict(pushed_mm=np.linalg.norm(place[i:lifted + 1] - place[i], axis=1).max())      # while the fork moved in
        if stopped < job.leaves[n] and not ridden:
            moved.append(dict(push, outcome="pickup failed"))
            continue
        landed = landing(t, c, TARGETS[n])
        moved.append(dict(landed, **(ridden or {}), **push, outcome=judge(ridden, landed, stopped < job.leaves[n])))
    bad = [r["outcome"] for r in moved if r["outcome"] != "placed"]
    return dict(outcome="arm stopped" if over.any() else bad[0] if bad else "placed", cassettes=moved, boxes=boxes,
                shifted=[n + 1 for n, b in enumerate(boxes) if b["most_mm"] > SHIFTED[0] or b["most_deg"] > SHIFTED[1]],
                waiting_shift_mm=max(b["most_mm"] for b in boxes))


def report(result):
    """The score in words."""
    for n, r in enumerate(result["cassettes"], 1):
        line = f"  cassette {n}: {r['outcome']}"
        if "slide_mm" in r:
            line += f", slid {r['slide_mm']:.2f} mm on the fork, landed {r['place_error_mm']:.2f} mm off"
        print(line)
    for n, b in enumerate(result["boxes"], 1):
        print(f"  box {n}: cassette moved up to {b['most_mm']:.2f} mm and {b['most_deg']:.2f} degrees"
              + (f", ended at x {b['x_mm']:+.1f}, y {b['y_mm']:+.1f} mm" if n in result["shifted"] else ""))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--accel", type=float, default=1.5, help="peak acceleration while carrying, m/s^2")
    p.add_argument("--other", type=float, default=0.8, help="peak acceleration of the other moves, m/s^2")
    p.add_argument("--mu", type=float, default=d.FRICTION)
    a = p.parse_args()
    clock, job = time.time(), Job(a.accel, a.other)
    log = run(job, a.mu)
    result = score(log, job)
    os.makedirs("runs", exist_ok=True)
    name = f"runs/job_accel{a.accel:g}_other{a.other:g}_mu{a.mu:g}"
    np.save(name + ".npy", log)
    json.dump(dict(seconds=job.t, **result), open(name + ".json", "w"), indent=1, default=float)
    print(f"{name}: {result['outcome']}, {job.t:.1f} s (took {time.time() - clock:.0f} s to simulate)")
    report(result)
