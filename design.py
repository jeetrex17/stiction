"""All dimensions, masses and friction. Both simulators get their shapes from here.

Units: metres, kilograms, seconds.
Axes: x = sideways, y = along the fork (travel direction), z = up.
Origin: centre of the cassette base when it sits on the pickup stand.
Every shape is a box: (name, centre xyz, size xyz).
The cassette's outside size and empty weight come from a published 200 mm wafer cassette.
Everything else is my own assumption.
"""
G = 9.81

# Cassette
MASS = 2.23                      # 0.9 kg empty + 25 wafers
BODY = (0.207, 0.214, 0.219)     # width, length, height
BAR = (0.014, 0.180, 0.008)      # side bar: how far it sticks out, length, thickness
BAR_BOTTOM = 0.180               # underside of the bar above the cassette base
COM_Z = BODY[2] / 2              # centre of mass, assumed at mid-height

# Fork
GAP = 0.005                      # clearance on each side
ARM = (0.012, 0.235, 0.010)      # width, length, thickness
HEEL_FRONT = -0.125              # y of the face where the arms join the heel

# Task
FRICTION = 0.30
STROKE = 0.50                    # distance from the pickup stand to the place stand
STAND = (0.170, 0.170, 0.050)
FLOOR = -0.900                   # floor height, so a dropped cassette lands on something
FORK_MASS = 20.0                 # of each moving fork part. Large, so the cassette can't push it around

# Arm (used by run_arm.py only)
TOOL_MASS = 1.5                  # real fork and mount, aluminium
TOOL_COM = (0, -0.170, 0.175)
TOOL_SIZE = (0.240, 0.200, 0.040)
SHAKE_HZ = 15.0                  # slowest natural shake of the empty arm in its reference pose
DAMPING = 0.05                   # how fast the shake dies: 0 never, 1 at once

PLACE_TOLERANCE = 0.005          # a transfer counts as "placed" within 5 mm of the target
TURN_TOLERANCE = 2.0             # and turned by less than 2 degrees


def cassette_boxes():
    boxes = [("body", (0, 0, BODY[2] / 2), BODY)]
    x = BODY[0] / 2 + BAR[0] / 2
    z = BAR_BOTTOM + BAR[2] / 2
    boxes += [("bar_left", (-x, 0, z), BAR), ("bar_right", (x, 0, z), BAR)]
    return boxes


def fork_boxes(gap=GAP):
    """Fork position 0 means the arm tops just touch the undersides of the bars."""
    x = BODY[0] / 2 + gap + ARM[0] / 2
    y = HEEL_FRONT + ARM[1] / 2
    z = BAR_BOTTOM - ARM[2] / 2
    outside = BODY[0] + 2 * gap + 2 * ARM[0]
    return [("arm_left", (-x, y, z), ARM), ("arm_right", (x, y, z), ARM),
            ("heel", (0, HEEL_FRONT - 0.015, z), (outside, 0.030, 0.020))]


def stand_boxes():
    z = -STAND[2] / 2
    return [("pickup", (0, 0, z), STAND), ("place", (0, STROKE, z), STAND)]


def ground_boxes():
    """The floor and the columns under the stands. They only matter if the cassette is dropped."""
    top = -STAND[2]
    size = (0.120, 0.120, top - FLOOR)
    return [("floor", (0, 0, FLOOR - 0.05), (6, 6, 0.1))] + [
        (name, (0, y, (top + FLOOR) / 2), size) for name, y in (("pickup_column", 0), ("place_column", STROKE))]


def box_inertia(mass, size):
    """Moments of inertia of a solid box about its centre."""
    x, y, z = size
    return (mass * (y*y + z*z) / 12, mass * (x*x + z*z) / 12, mass * (x*x + y*y) / 12)
