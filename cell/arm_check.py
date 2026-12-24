"""Can the arm follow the fork?  Run from the main folder:  python cell/arm_check.py
Compares joint speeds with the UR10e limits, and measures how far the path stays from a singular pose."""
import os
import sys
import numpy as np

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__)))]
from cell import looks
import arm
import design as d
from motion import Transfer

LIMIT = np.array([120, 120, 180, 180, 180, 180])     # deg/s, from ur10e/joint_limits.yaml
DT = .004


def jacobian(q, base):
    L = arm.links(q, base)
    return np.array([np.r_[np.cross(l[:3, 2], L[-1][:3, 3] - l[:3, 3]), l[:3, 2]] for l in L[1:]]).T


for kind, time in [("trapezoid", .7), ("trapezoid", .8), ("trapezoid", .9), ("scurve", .95), ("quintic", .95)]:
    move, robot = Transfer(kind, d.STROKE, time), looks.Arm()
    q = []
    for t in np.arange(0, move.duration, DT):
        robot.poses(*move.fork(t))
        assert robot.error < 1e-6, "arm cannot reach"
        q.append(robot.q)
    q = np.degrees(np.unwrap(q, axis=0))
    speed = np.abs(np.gradient(q, DT, axis=0)).max(0)
    # Smallest singular value: 0 means the arm has lost a direction it can move in
    margin = min(np.linalg.svd(jacobian(np.radians(x), robot.base), compute_uv=False)[-1] for x in q[::10])
    print(f"{kind:9s} {time:.2f} s  peak speed {(speed / LIMIT).max():4.0%} of the limit   "
          f"wrist 2 from {q[:, 4].min():.0f} to {q[:, 4].max():.0f} deg   smallest singular value {margin:.3f}")
