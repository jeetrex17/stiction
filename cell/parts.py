"""Every modelled part, one function each. All are my own simple designs."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import design as d
import layout as L
from shapes import Part


def cassette():
    """A plain 25-wafer cassette. Outside size and side bars match the collision boxes in design.py."""
    p, m = Part("cassette"), "cassette"
    x, y, H = d.BODY[0] / 2, d.BODY[1] / 2, d.BODY[2]
    pitch, zc = 0.00635, 0.112                  # wafer spacing, wafer centre height
    for s in (-1, 1):
        for e in (-1, 1):                       # corner posts
            p.span((s * (x - .014), e * (y - .018), 0), (s * x, e * y, H), m, .002)
        for i in range(26):                     # upright fins between the wafers
            yy = (i - 12.5) * pitch
            p.span((s * (x - .005), yy - .0009, .010), (s * x, yy + .0009, H - .004), m, 0)
        for z in (.006, .100, H - .006):        # long rails that hold the fins
            p.span((s * (x - .006), -y + .01, z - .006), (s * x, y - .01, z + .006), m, .001)
        c, (w, l, h) = [c for n, c, _ in d.cassette_boxes() if n == "bar_left"][0], d.BAR
        p.box((s * abs(c[0]), c[1], c[2]), (w, l, h), m, .0008)      # side bar that the fork lifts
        p.span((s * .050, -y + .003, 0), (s * .060, y - .003, .010), m, .0015)      # runner it stands on
    for e in (-1, 1):                           # end frames
        for z in (.012, .072):
            p.span((-x + .010, e * (y - .008), z - .008), (x - .010, e * (y - .002), z + .008), m, .0015)
    for i in range(25):
        yy = (i - 12) * pitch
        p.cylinder((0, yy - .00036, zc), (0, yy + .00036, zc), .098, "wafer", 0, sides=96)
    return p.finish()


def fork():
    """The two-rail fork: exactly the collision boxes in design.py."""
    p = Part("fork")
    for _, c, s in d.fork_boxes():
        p.box(c, s, "fork", .0008)
    return p.finish()


def mount():
    """Bracket between the fork and the arm's flange. Two beams and a round plate."""
    p = Part("mount")
    fx, fy, fz = L.FLANGE
    heel = d.HEEL_FRONT - .030
    p.cylinder((fx, fy, fz), (fx, fy + .012, fz), .045, "steel", .001, sides=72)
    p.span((-.070, fy + .012, fz - .030), (.070, fy + .024, fz + .030), "alu", .002)
    for s in (-1, 1):
        p.span((s * .034, fy + .024, fz - .010), (s * .060, heel, fz + .010), "alu", .002)
        for z in (-.020, .020):
            p.screw((s * .062, fy + .012, fz + z), .004, (0, -1, 0))
    p.span((-.080, heel - .006, fz - .012), (.080, heel, fz + .012), "alu", .001)
    return p.finish()


def pedestal():
    """Column the arm stands on, with a cable cover and a small control box."""
    p = Part("pedestal")
    x, y, top = L.ROBOT
    z = L.FLOOR
    p.span((x - .22, y - .22, z), (x + .22, y + .22, z + .025), "steel", .003)
    p.span((x - .095, y - .095, z + .025), (x + .095, y + .095, top - .02), "white", .012)
    p.cylinder((x, y, top - .02), (x, y, top), .115, "alu", .002, sides=80)
    p.span((x + .095, y - .035, z + .05), (x + .120, y + .035, top - .10), "dark", .004)
    p.span((x - .075, y - .118, -.35), (x + .075, y - .095, -.12), "grey", .006)
    p.cylinder((x, y - .118, -.19), (x, y - .130, -.19), .022, "yellow", .002)
    p.cylinder((x, y - .130, -.19), (x, y - .146, -.19), .016, "red", .003)
    for sx in (-1, 1):
        for sy in (-1, 1):
            p.screw((x + sx * .185, y + sy * .185, z + .025), .010)
    return p.finish()


def stands():
    """Pickup and place stands with their columns: exactly the collision boxes in design.py."""
    p = Part("stands")
    for _, c, size in d.stand_boxes():
        p.box(c, size, "alu", .002)
        for sx in (-1, 1):
            for sy in (-1, 1):
                p.screw((c[0] + sx * .072, c[1] + sy * .072, -.0015), .004)
    for name, c, size in d.ground_boxes():
        if name != "floor":
            p.box(c, size, "white", .006)
            for sx in (-1, 1):                  # small feet
                p.span((sx * .058, c[1] - .03, L.FLOOR), (sx * .090, c[1] + .03, L.FLOOR + .006), "steel", .001)
    return p.finish()


def process_tool():
    """Generic process tool front, our own design."""
    p = Part("process_tool")
    z = L.FLOOR
    y = 1.10
    for x0, x1 in ((-1.25, -.462), (-.455, .455), (.462, 1.25)):
        p.span((x0, y, z + .10), (x1, y + .80, z + 2.0), "white", .008)
    p.span((-1.24, y + .03, z), (1.24, y + .79, z + .10), "dark", .004)
    p.span((-.300, y - .006, -.030), (.300, y + .004, .420), "grey", .010)        # load door
    p.span((-.262, y - .009, .010), (.262, y - .003, .385), "glass", .012)
    p.span((-.90, y - .030, .16), (-.60, y + .004, .40), "dark", .010)            # operator screen
    p.span((-.885, y - .032, .178), (-.615, y - .029, .385), "screen", .002)
    for i in range(4):
        p.span((-.872, y - .0335, .345 - i * .040), (-.872 + .10 + .035 * (i % 3), y - .0318, .357 - i * .040), ("green", "blue", "blue", "yellow")[i], .0005)
    for i, col in enumerate(("red", "yellow", "green")):
        p.cylinder((-.75 + i * .06, y, .09), (-.75 + i * .06, y - .018, .09), .016, col, .003, sides=32)
    for i in range(12):                         # louvres
        p.span((.60, y - .004, -.62 + i * .022), (1.10, y + .002, -.61 + i * .022), "grey", .001)
    p.span((-1.25, y - .003, .62), (1.25, y + .002, .66), "blue", .001)
    for i, col in enumerate(("green", "yellow", "red")):                           # signal tower
        p.cylinder((1.05, y + .10, 1.10 + i * .055), (1.05, y + .10, 1.152 + i * .055), .026, col, .003, sides=32)
    return p.finish()


def room():
    """Cleanroom shell: raised floor, wall panels, filter ceiling with lights."""
    p = Part("room")
    z, top = L.FLOOR, L.FLOOR + 2.75
    tile, n = .60, 6
    for i in range(-n, n):
        for j in range(-n, 5):
            a, b = i * tile + .1, j * tile + .02
            p.span((a + .0015, b + .0015, z - .03), (a + tile - .0015, b + tile - .0015, z), "floor", .002)
    p.span((-3.6, -3.7, z - .06), (3.8, 3.1, z - .031), "dark", 0)
    for i in range(6):                          # back wall
        p.span((-3.5 + i * 1.2 + .003, 1.95, z), (-2.3 + i * 1.2 - .003, 2.0, top), "white", .004)
    for i in range(5):                          # side wall behind the robot
        p.span((3.3, -3.4 + i * 1.1 + .003, z), (3.35, -2.3 + i * 1.1 - .003, top), "white", .004)
    for j in range(4):                          # neighbouring tools along that wall
        y = -3.1 + j * 1.15
        p.span((2.55, y, z + .08), (3.28, y + 1.10, z + 1.95), "panel", .010)
        p.span((2.542, y + .12, z + .95), (2.552, y + .98, z + 1.65), "glass", .006)
        p.span((2.540, y + .20, z + .66), (2.552, y + .48, z + .84), "screen", .004)
        for k, col in enumerate(("green", "yellow", "red")):
            p.cylinder((2.75, y + .2, z + 1.96 + k * .055), (2.75, y + .2, z + 2.012 + k * .055), .024, col, .003, sides=24)
    for i in range(-3, 3):                      # ceiling: filters and light strips
        for j in range(-3, 2):
            p.span((i * 1.2 + .03, j * 1.2 + .03, top), (i * 1.2 + 1.17, j * 1.2 + 1.17, top + .02), "panel", .004)
        p.span((i * 1.2 - .06, -3.5, top - .012), (i * 1.2 + .06, 2.4, top - .002), "light", .001)
    # floor marking round the robot's parking place
    x, y = L.ROBOT[:2]
    for a, b in (((-.52, -.56), (.52, -.50)), ((-.52, .50), (.52, .56)), ((-.52, -.56), (-.46, .56)), ((.46, -.56), (.52, .56))):
        p.span((x + a[0], y + a[1], z), (x + b[0], y + b[1], z + .0012), "yellow", 0)
    return p.finish()


ALL = [cassette, fork, mount, pedestal, stands, process_tool, room]
