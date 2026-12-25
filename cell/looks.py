"""Where every visual mesh goes, for both simulators. Pictures only: nothing here can collide.

static()     -> [(name, mesh file, 4x4 pose)] for everything that stands still
Arm().poses(y, z, x=0) -> the same list for the arm, given the fork position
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


def at(x=0, y=0, z=0, rx=0, rz=0):
    return arm.pose((x, y, z), (rx, 0, rz))


PARKED = (*L.ROBOT[:2], 0)                                # x, y and turn of the robot at the stands


def robot_pose(base=PARKED):
    return at(base[0], base[1], L.FLOOR, rz=base[2])


def static(lid_open=0, turn=0, base=PARKED, tool=True):
    """lid_open: how far the opener has lifted the lid of the box facing the stands, in degrees.
    turn: turntable angle in radians. base: x, y and turn of the robot.
    tool: False leaves out the tool, for cameras that stand inside it."""
    robot = robot_pose(base)
    post = robot @ at(z=L.TABLE_Z)                              # the pedestal and the opener do not turn
    table = post @ at(rz=turn)
    out = [(n, n, at()) for n in ("stands", "between_bays", "room", "ceiling")]
    if tool:
        out += [("process_tool", "process_tool", at()), ("process_tool_next", "next_tool", at())]
    rack = robot_pose((*L.RACK[:2], np.radians(L.RACK[2]))) @ np.linalg.inv(robot_pose())
    out += [("rack", "rack", rack), ("rack_next", "rack", rack @ at(y=1.55))]
    out += [("base", "base", robot), ("housing", "housing", robot @ at(z=L.HOUSING_Z)),
            ("turntable", "turntable", table), ("pedestal", "pedestal", post)]
    swing = np.radians(-lid_open)
    facing = round(-turn / (np.pi / 2)) % 4
    for k in range(4):
        box = table @ at(rz=k * np.pi / 2) @ at(-L.BOX_OUT, -L.BOX_SIDE, L.HOLDER)
        out += [(f"lotbox_base_{k}", "lotbox_base", box),
                (f"lotbox_lid_{k}", "lotbox_lid", box @ at(0, *L.HINGE, rx=swing if k == facing else 0))]
    out.append(("opener", "opener", post @ at(0, -L.BOX_SIDE + L.HINGE[0], L.HOLDER + L.HINGE[1], rx=swing)))
    return [("look_" + name, mesh(part), T) for name, part, T in out]


class Arm:
    """Remembers the last joint angles, so the arm moves smoothly from one pose to the next."""
    def __init__(self):
        self.q, self.base = L.START, at(*L.ROBOT)

    def poses(self, y, z, x=0):
        T = at(x, y, z)
        T[:3, :3] = np.column_stack([[1, 0, 0], [0, 0, -1], [0, 1, 0]])      # flange faces along the fork
        T[:3, 3] += L.FLANGE
        self.q, self.error = arm.solve(T, self.q, self.base)
        return self.at(self.q)

    def at(self, q, base=PARKED):
        T = robot_pose(base) @ at(z=L.FLANGE_Z)
        return [("arm_" + n, mesh("arm_" + n), link @ arm.pose(*off))
                for link, (n, off) in zip(arm.links(q, T), arm.MESHES.items())]


def rotation(q):
    """(w, x, y, z) to a rotation matrix."""
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)], [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def quat(T):
    """Rotation matrix to (w, x, y, z)."""
    R = T[:3, :3]
    K = np.array([[R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0], [R[0, 1] + R[1, 0], R[1, 1] - R[0, 0] - R[2, 2], 0, 0],
                  [R[0, 2] + R[2, 0], R[1, 2] + R[2, 1], R[2, 2] - R[0, 0] - R[1, 1], 0],
                  [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], np.trace(R)]]) / 3
    x, y, z, w = np.linalg.eigh(K)[1][:, -1]
    return np.array([w, x, y, z]) * (1 if w >= 0 else -1)


VIEWS = {   # camera position, look at, lens (mm, for a 36 mm wide picture), hidden parts, rides on the robot?
    "map": ((2.75, -4.90, 9.10), (2.75, -1.50, -.90), 34, ("ceiling",), False),
    "follow": ((0, -1.60, 2.35), (-.05, .80, .85), 20, (), True),
    "corner": ((2.20, -4.20, 1.60), (5.30, -2.10, -.12), 24, (), False),
    "dock": ((2.10, -2.45, 1.35), (.36, .20, .12), 25, (), False),
    "tool": ((-1.62, -1.92, 1.05), (.30, .18, .20), 26, ("process_tool",), False),
    "carry": ((-1.05, -1.05, .80), (.17, .10, .20), 48, ("process_tool",), False),
    "landing": ((-.95, -.55, .62), (.02, .38, .12), 38, ("process_tool",), False),
    "pickup": ((-.50, -.72, .72), (.36, .00, .19), 40, ("process_tool",), False),
    "lid": ((-.42, -.62, 1.00), (.40, .06, .34), 40, ("process_tool",), False),
    "under": ((-.35, -.62, .46), (.40, -.02, .22), 48, ("process_tool",), False),
    "boxes": ((-.86, -.78, 1.78), (-.02, -.04, 1.03), 37, ("lotbox_lid", "opener", "process_tool"), True),
}


def base_of(row):
    """x, y and turn of the robot in one row of a recording. In a recording of job.py it stands still."""
    return row[55:58] if len(row) > 55 else PARKED


def snapshot(row):
    """[(name, mesh file, 4x4 pose)] for every part, at one row of a recorded trip or job."""
    lid = row[58] if len(row) > 58 else 0
    fork = np.eye(4)
    fork[:3, 3], fork[:3, :3] = row[1:4], row[4:13].reshape(3, 3)
    out = [(name.removeprefix("look_"), file, T) for name, file, T in static(L.LID_OPEN * float(lid), row[19], base_of(row))]
    out += Arm().at(row[13:19], base_of(row)) + [("fork", mesh("fork"), fork), ("mount", mesh("mount"), fork)]
    for n in range(4):
        T = np.eye(4)
        T[:3, 3], T[:3, :3] = row[20 + 7 * n:23 + 7 * n], rotation(row[23 + 7 * n:27 + 7 * n])
        out.append((f"cassette_{n}", mesh("cassette"), T))
    return out
