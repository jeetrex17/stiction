"""Do any drawn parts cut into each other during an ideal transfer?
Run:  Blender -b --factory-startup -P clearance.py
Checks a pose every 10 mm of fork travel. It finds crossing surfaces, not a part fully inside another."""
import itertools
import os
import sys
import numpy as np
from mathutils.bvhtree import BVHTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm
from scene import Cell, shift
from motion import Transfer          # parts.py has put the main folder on the path

LINKS = ["arm_" + n for n in arm.MESHES]
# These touch on purpose: neighbouring arm links, the bolted joints, and the cassette on its supports
TOUCH = {frozenset(p) for p in [*zip(LINKS, LINKS[1:]), ("arm_wrist3", "mount"), ("mount", "fork"), ("fork", "cassette"),
                                ("cassette", "stands"), ("arm_base", "pedestal"), ("pedestal", "room"), ("stands", "room"),
                                ("process_tool", "room")]}

c = Cell()
move = Transfer("trapezoid", .5, .8)
c.fork(*move.fork(0))


def tree(o):
    return BVHTree.FromPolygons([o.matrix_world @ v.co for v in o.data.vertices], [p.vertices for p in o.data.polygons])


moving = LINKS[1:] + ["fork", "mount", "cassette"]
trees = {n: tree(o) for n, o in c.o.items()}
pairs = [(a, b) for a, b in itertools.combinations(c.o, 2) if frozenset((a, b)) not in TOUCH and (a in moving or b in moving)]
held = move.window("lift")[0], move.window("lower")[1]
hits, count, last = {}, 0, np.array([9, 9])
for t in np.arange(0, move.duration, .002):
    y, z = move.fork(t)
    if np.linalg.norm(last - [y, z]) < .01:
        continue
    last, count = np.array([y, z]), count + 1
    assert c.fork(y, z) < 1e-6, "arm cannot reach"
    c.o["cassette"].matrix_world = shift(0, y, max(z, 0)) if held[0] <= t <= held[1] else shift(0, 0 if t < held[0] else .5, 0)
    for n in moving:
        trees[n] = tree(c.o[n])
    for a, b in pairs:
        if trees[a].overlap(trees[b]):
            hits.setdefault(f"{a} / {b}", []).append(round(float(t), 2))
print(f"CLEAR {count} poses, {len(pairs)} pairs, overlaps:", {k: (v[0], v[-1]) for k, v in hits.items()} or "none")
