"""Where every visual mesh goes, for both simulators. Pictures only: nothing here can collide.

static()     -> [(name, mesh file, 4x4 pose)] for everything that stands still
Arm().poses(y, z) -> the same list for the arm, given the fork position
"""
import os
import sys
import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, here)
import arm
import layout as L

def mesh(name):
    return f"{here}/meshes/{name}.glb"


def at(x=0, y=0, z=0):
    return arm.pose((x, y, z), (0, 0, 0))


def static():
    return [("look_" + name, mesh(name), at()) for name in ("pedestal", "stands", "process_tool", "room")]


class Arm:
    """Remembers the last joint angles, so the arm moves smoothly from one pose to the next."""
    def __init__(self):
        self.q, self.base = L.START, at(*L.ROBOT)

    def poses(self, y, z):
        T = at(0, y, z)
        T[:3, :3] = np.column_stack([[1, 0, 0], [0, 0, -1], [0, 1, 0]])      # flange faces along the fork
        T[:3, 3] += L.FLANGE
        self.q, self.error = arm.solve(T, self.q, self.base)
        return [("arm_" + n, mesh("arm_" + n), link @ arm.pose(*off))
                for link, (n, off) in zip(arm.links(self.q, self.base), arm.MESHES.items())]


def quat(T):
    """Rotation matrix to (w, x, y, z)."""
    R = T[:3, :3]
    K = np.array([[R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0], [R[0, 1] + R[1, 0], R[1, 1] - R[0, 0] - R[2, 2], 0, 0],
                  [R[0, 2] + R[2, 0], R[1, 2] + R[2, 1], R[2, 2] - R[0, 0] - R[1, 1], 0],
                  [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], np.trace(R)]]) / 3
    x, y, z, w = np.linalg.eigh(K)[1][:, -1]
    return np.array([w, x, y, z]) * (1 if w >= 0 else -1)
