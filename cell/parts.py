"""Every modelled part, one function each.
The mobile robot's shapes are inspired by a published patent, credited in the README. The rest is my own simple design."""
import math
import os
import sys
import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import design as d
import layout as L
from shapes import Part, round_rect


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


# Lot boxes of the mobile robot
def _box_rings(side=14, corner=6):
    bottom, seam, top = (round_rect(*s, r, side, corner) for s, r in ((L.BOX_BOTTOM, .022), (L.BOX_SEAM, .026), (L.BOX_TOP, .030)))
    at = lambda a, b, h: a.lerp(b, h)
    edge = []
    for a, b in zip(bottom, seam):
        z = L.seam(at(a, b, .6).y)
        q = at(a, b, z / .2)
        edge.append(Vector((q.x, q.y, z)))
    return bottom, edge, top


def _shrink(ring, t):
    """Move a ring inwards by t, for wall thickness."""
    out = []
    for q in ring:
        n = Vector((q.x, q.y))
        s = 1 - t / max(abs(n.x), abs(n.y))
        out.append(Vector((q.x * s, q.y * s, q.z)))
    return out


def _bead(p, edge, z0, z1, mat):
    grow, back = _shrink(edge, -.0065), _shrink(edge, .003)
    lift = lambda ring, z: [q + Vector((0, 0, z)) for q in ring]
    p.loft([lift(back, z0), lift(grow, z0), lift(grow, z1), lift(back, z1)], mat, loop=True)


def lotbox_base():
    p, m = Part("lotbox_base"), "boxbase"
    bottom, edge, _ = _box_rings()
    low = [Vector((q.x, q.y, 0)) for q in bottom]
    outer = [[a.lerp(b, k / 6) for a, b in zip(low, edge)] for k in range(7)]
    inside = [_shrink(r, .004) for r in outer]
    inside[0] = [q + Vector((0, 0, L.BOX_FLOOR)) for q in inside[0]]
    p.loft(outer + inside[::-1], m)
    _bead(p, edge, -.006, -.0004, m)
    hy, hz = L.HINGE
    for s in (-1, 1):
        # corner columns beside the hinges, stopping short of the floor
        slab = lambda x, y0, y1, z: [Vector((s * a, b, z)) for a, b in ((x, y0), (x + .009, y0), (x + .009, y1), (x, y1))]
        p.loft([slab(.1195, .094, .110, .045), slab(.1375, .070, .124, .184)], m)
        # hinge brackets
        for x in (.058, .082):
            p.extrude([(hy - .012, hz - .034), (hy - .006, hz - .004), (hy + .006, hz + .006), (hy + .006, hz - .006)],
                      s * x, s * (x + .003), "dark", .0005, axis="x")
        # latch posts and hooks
        p.span((s * .058, -.134, .040), (s * .080, -.122, .064), "dark", .0015)
    p.cylinder((-.092, hy, hz), (.092, hy, hz), .0028, "steel", .0003, sides=20)
    return p.finish()


def lotbox_lid():                               # Origin on the hinge line, so it can simply be turned
    p, m = Part("lotbox_lid"), "boxlid"
    _, edge, top = _box_rings()
    zt = L.BOX_H - .010
    high = [Vector((q.x, q.y, zt)) for q in top]
    outer = [[a.lerp(b, k / 6) for a, b in zip(edge, high)] for k in range(7)]
    outer.append([Vector((q.x * .975, q.y * .975, zt + .003)) for q in high])
    inside = [_shrink(r, .004) for r in outer[:-1]]
    inside[-1] = [q - Vector((0, 0, .004)) for q in inside[-1]]
    p.loft(inside[::-1] + outer, m)
    _bead(p, edge, .0004, .006, m)
    w, l = L.BOX_TOP[0] / 2, L.BOX_TOP[1] / 2
    p.cylinder((0, 0, zt), (0, 0, L.BOX_H), .023, m, .001)                        # plate the opener grips
    for s in (-1, 1):                           # raised pads either side of the tapering channel
        pad = [(s * (w - .010), -l + .008), (s * (w - .010), -.026), (s * (w - .022), -.018), (s * (w - .022), .018),
               (s * (w - .010), .026), (s * (w - .010), l - .008), (s * .046, l - .008), (s * .030, -l + .008)]
        p.extrude(pad, zt, L.BOX_H, m, .003)
        for y in (-.085, .085):
            p.screw((s * (w - .024), y, L.BOX_H), .0028)
        # stiffening ribs down the sides and front
        for y in (-.016, .004):
            a, b = Vector((s * .1385, y * 1.08, .126)), Vector((s * (w + .001), y, zt - .006))
            n = (b - a)
            p.box((a + b) / 2, (.004, .007, n.length), m, .001, n.to_track_quat("Z", "Y").to_matrix().to_4x4())
        a, b = Vector((s * .052, -.1255, .080)), Vector((s * .046, -l - .001, zt - .006))
        p.box((a + b) / 2, (.007, .004, (b - a).length), m, .001, (b - a).to_track_quat("Z", "X").to_matrix().to_4x4())
        # latch clip hanging from the lid
        p.span((s * .056, -.1335, .070), (s * .082, -.1290, .104), "steel", .001)
        for x in (.060, .078):
            p.span((s * (x - .001), -.146, .040), (s * (x + .001), -.128, .100), "steel", .0006)
        hy, hz = L.HINGE
        p.extrude([(hy - .026, hz + .010), (hy + .004, hz + .006), (hy + .004, hz - .003), (hy - .010, hz)],
                  s * .064, s * .080, "dark", .001, axis="x")
    p.bm.transform(Matrix.Translation((0, -L.HINGE[0], -L.HINGE[1])))
    return p.finish()


# Turntable and box holders
def box_poses():
    """Position and heading of the four lot boxes about the pedestal (a pinwheel)."""
    first = Matrix.Translation((-L.BOX_OUT, -L.BOX_SIDE, 0))
    return [Matrix.Rotation(math.pi / 2 * k, 4, "Z") @ first for k in range(4)]


def turntable():
    p = Part("turntable")
    corners = [m @ Vector((sx * .150, sy * .143, 0)) for m in box_poses() for sx in (-1, 1) for sy in (-1, 1)]
    corners = sorted({(round(c.x, 4), round(c.y, 4)) for c in corners}, key=lambda c: math.atan2(c[1], c[0]))
    hull = []                                   # convex outline (Andrew's method)
    pts = sorted(corners)
    for seq in (pts, pts[::-1]):
        chain = []
        for c in seq:
            while len(chain) > 1 and ((chain[-1][0] - chain[-2][0]) * (c[1] - chain[-2][1])
                                      - (chain[-1][1] - chain[-2][1]) * (c[0] - chain[-2][0])) <= 0:
                chain.pop()
            chain.append(c)
        hull += chain[:-1]
    outline = []
    for a, b in zip(hull, hull[1:] + hull[:1]):  # cut two finger notches in each long edge
        a, b = Vector(a), Vector(b)
        outline.append(a)
        if (b - a).length > .30:
            n = Vector((-(b - a).y, (b - a).x)).normalized() * .014
            for t in (.40, .56):
                c, e = a.lerp(b, t), a.lerp(b, t + .06)
                outline += [c, c + (e - c) * .15 + n, e - (e - c) * .15 + n, e]
    p.extrude([tuple(q) for q in outline], -L.TABLE_T, 0, "alu", .0015)
    p.cylinder((0, 0, 0), (0, 0, .006), .085, "steel", .001, sides=72)
    for k in range(8):
        a = math.pi / 4 * k
        p.screw((.073 * math.cos(a), .073 * math.sin(a), .006), .0045)
    # holders: floor plate, low rim, four taller corner walls
    w, l = L.BOX_BOTTOM[0] + .018, L.BOX_BOTTOM[1] + .018
    ring = round_rect(w, l, .030)
    rim = _shrink([Vector((q.x, q.y, 0)) for q in ring], -.007)
    n = len(ring)
    for pose in box_poses():
        h = Part("h")
        h.extrude([(q.x, q.y) for q in ring], 0, L.HOLDER, "holder", .0008)
        wall = lambda idx, z: h.loft([[Vector((ring[i].x, ring[i].y, 0)) for i in idx], [rim[i].copy() for i in idx],
                                      [rim[i] + Vector((0, 0, z)) for i in idx], [Vector((ring[i].x, ring[i].y, z)) for i in idx]],
                                     "holder", closed=False, loop=True)
        for c in range(4):                      # each corner arc is 7 points, each side 13
            s = c * 20
            wall([(s + i) % n for i in range(-5, 12)], .034)
            wall([(s + i) % n for i in range(11, 16)], .014)
        for sx, sy in ((-1, -1), (1, -1), (-1, 1), (1, 1), (0, 0)):
            h.screw((sx * .06, sy * .06, L.HOLDER), .004)
        h.span((-.085, -.02, L.HOLDER - .001), (-.050, .02, L.HOLDER + .0008), "dark", .0003)
        h.bm.transform(pose)
        tmp = bpy.data.meshes.new("t")
        h.bm.to_mesh(tmp)
        offset = [p.slots.index(s) if s in p.slots else (p.slots.append(s) or len(p.slots) - 1) for s in h.slots]
        start = len(p.bm.faces)
        p.bm.from_mesh(tmp)
        p.bm.faces.ensure_lookup_table()
        for f in p.bm.faces[start:]:
            f.material_index = offset[f.material_index]
    return p.finish()


# Pedestal (the short centre post) and lid opener
def hinge_in_robot():
    """Lid hinge line of the first box, in robot coordinates measured from the turntable top."""
    return -L.BOX_OUT, -L.BOX_SIDE + L.HINGE[0], L.HOLDER + L.HINGE[1]


def pedestal():
    p = Part("pedestal")
    h = L.FLANGE_Z - L.TABLE_Z
    p.cylinder((0, 0, -.004), (0, 0, h - .012), L.PEDESTAL_R, "alu", .001, sides=80)
    p.cylinder((0, 0, h - .012), (0, 0, h), .098, "alu", .002, sides=80)
    for k in range(6):                          # clips round the foot
        a = math.pi / 3 * k
        c = Vector((math.cos(a), math.sin(a), 0))
        p.box(c * .058 + Vector((0, 0, .026)), (.016, .018, .014), "dark", .001, Matrix.Rotation(a, 4, "Z"))
    hx, hy, hz = hinge_in_robot()
    p.span((-.100, .030, hz + .022), (-.030, .098, hz + .064), "alu", .0015)      # opener block, two halves
    p.span((-.100, .030, hz - .022), (-.030, .098, hz + .021), "alu", .0015)
    for y in (.040, .088):
        for z in (hz - .012, hz + .054):
            p.screw((-.100, y, z), .0035, (-1, 0, 0))
    p.cylinder((-.100, hy, hz), (-.114, hy, hz), .010, "steel", .001)             # pivot shaft
    p.cylinder((-.062, .048, .070), (-.062, .118, .070), .027, "dark", .002)      # opener motor
    p.span((-.080, .020, .064), (-.044, .050, .076), "alu", .001)
    for z in (.130, .165):                      # cable arms on the far side
        p.cylinder((.050, -.010, z), (.135, -.030, z), .0035, "steel", .0005, sides=16)
        p.span((.046, -.018, z - .010), (.066, .000, z + .010), "dark", .001)
    return p.finish()


def opener():
    """Lid opener. Origin on the lid hinge line, drawn in the closed position."""
    p, m = Part("opener"), "alu"
    hx, hy, hz = hinge_in_robot()
    x0, x1 = -.124, -.112                       # plane of the crank, between the pedestal and the box
    top = L.BOX_H - L.HINGE[1] + .034           # above the lid
    p.extrude([(.008, -.004), (.004, .009), (-.131, top + .010), (-.151, top + .010), (-.151, top - .002), (-.006, -.009)],
              x0, x1, m, .0015, axis="x")
    p.span((x0, -.151, top - .002), (hx - .010, -.131, top + .010), m, .0015)      # across to the lid centre
    p.cylinder((hx, -.141, top + .016), (hx, -.141, top - .012), .006, "steel", .0005, sides=24)
    p.cylinder((hx, -.141, top - .010), (hx, -.141, L.BOX_H - L.HINGE[1] + .001), .008, "dark", .001, r2=.019, sides=40)
    return p.finish()


# Housing with sensors and charger
def housing():
    p = Part("housing")
    w, l, h = L.HOUSING
    x, y = w / 2, l / 2
    p.span((-x, -y, 0), (x, y, h), "white", .004)
    p.span((-x + .004, -y + .004, h), (x - .004, y - .004, h + .012), "dark", .002)
    p.cylinder((0, 0, h), (0, 0, L.TABLE_Z - L.TABLE_T - L.HOUSING_Z), .120, "steel", .001, sides=72)
    f = -y                                      # front plate
    p.span((-x + .012, f - .003, .012), (x - .012, f, h - .012), "panel", .001)
    for sx in (-1, 1):
        for z in (.028, h - .028):
            p.screw((sx * (x - .030), f - .003, z), .005, (0, -1, 0))
    p.span((-.010, f - .040, .095), (.290, f - .028, .385), "grey", .003)         # wireless charger
    for sx in (.006, .274):
        for z in (.111, .369):
            p.cylinder((sx, f, z), (sx, f - .042, z), .008, "steel", .0008, sides=24)
    for i in range(8):
        p.screw((.040 + i * .031, f - .040, .118), .0055, (0, -1, 0))
    for bx, col in ((-.180, "red"), (.190, "green")):                             # buttons above it
        p.cylinder((bx, f, .430), (bx, f - .012, .430), .029, "dark", .002)
        p.cylinder((bx, f - .010, .430), (bx, f - .026, .430), .019, col, .003)
    p.cylinder((.004, f, .420), (.004, f - .010, .420), .024, "steel", .002)
    p.cylinder((.004, f - .010, .420), (.004, f - .020, .420), .013, "blue", .002)
    p.span((-.245, f - .045, .275), (-.125, f - .003, .335), "dark", .008)        # socket cover
    p.extrude(round_slot(-.115, .060, .012, .030), f - .005, f - .002, "dark", .0004, axis="y")
    # sides: sockets, conical knob, handle
    for sy in (-.24, .20):
        p.span((-x - .004, sy, .070), (-x, sy + .046, .150), "dark", .001)
        for z in (.092, .128):
            p.cylinder((-x - .004, sy + .023, z), (-x - .0055, sy + .023, z), .014, "grey", .0005)
    p.cylinder((-x, -.02, .330), (-x - .050, -.02, .330), .030, "dark", .003, r2=.022)
    p.cylinder((x, -.12, .20), (x + .045, -.12, .20), .008, "steel", .001)
    p.cylinder((x, .02, .20), (x + .045, .02, .20), .008, "steel", .001)
    p.cylinder((x + .045, -.128, .20), (x + .045, .028, .20), .008, "steel", .002)
    # time-of-flight sensor on a bracket at a top corner
    c = Vector((-x - .052, -y + .085, 0))
    p.span((-x - .060, -y + .050, h - .140), (-x, -y + .120, h - .122), "alu", .002)
    p.cylinder(c + Vector((0, 0, h - .122)), c + Vector((0, 0, h - .098)), .045, "dark", .002, sides=64)
    p.cylinder(c + Vector((0, 0, h - .098)), c + Vector((0, 0, h - .030)), .042, "glass", .001, sides=64)
    p.cylinder(c + Vector((0, 0, h - .030)), c + Vector((0, 0, h - .010)), .044, "grey", .003, sides=64)
    # laser safety scanners under two opposite corners
    for sx, sy in ((-1, -1), (1, 1)):
        q = Vector((sx * (x + .010), sy * (y + .010), 0))
        p.span(q + Vector((-.075, -.075, -.010)), q + Vector((.075, .075, -.001)), "alu", .002)
        p.span(q + Vector((-.048, -.048, -.060)), q + Vector((.048, .048, -.010)), "yellow", .004)
        p.cylinder(q + Vector((0, 0, -.060)), q + Vector((0, 0, -.078)), .040, "dark", .002, sides=56)
        p.cylinder(q + Vector((0, 0, -.078)), q + Vector((0, 0, -.118)), .046, "glass", .010, r2=.034, sides=56)
    return p.finish()


def round_slot(x, z, r, h):
    a = [(x + r * math.cos(math.radians(t)), z + h + r * math.sin(math.radians(t))) for t in range(0, 181, 15)]
    return a + [(x + r * math.cos(math.radians(t)), z - h + r * math.sin(math.radians(t))) for t in range(180, 361, 15)]


# Mobile base
def base():
    p = Part("base")
    w, l, h = L.BASE
    z0 = L.BASE_LIFT
    rings = []
    for k, (z, s) in enumerate([(0, .90), (.012, .94), (.07, .975), (.16, 1), (.25, .995), (.33, .965), (h - .012, .935), (h, .915)]):
        rings.append([Vector((q.x, q.y, z0 + z)) for q in round_rect(w * s, l * s, .16 * s, side=10, corner=12)])
    p.loft(rings, "white")
    for s in (-1, 1):                           # large round wheel cover on the front and back faces
        y = lambda t: s * (l / 2 + t)
        p.cylinder((0, y(-.040), .205), (0, y(.004), .205), .150, "panel", .006, sides=96)
        p.cylinder((0, y(-.030), .205), (0, y(.0075), .205), .108, "dark", .003, sides=96)
        p.cylinder((0, y(-.030), .205), (0, y(.013), .205), .098, "white", .006, sides=96)
    belt = round_rect(w * 1.004, l * 1.004, .160, side=10, corner=12)             # dark laser slot round the corners
    p.loft([[Vector((q.x, q.y, z)) for q in belt] for z in (.225, .250)], "dark", caps=(False, False))
    trim = round_rect(w * .968, l * .968, .155, side=10, corner=12)
    p.loft([[Vector((q.x * k, q.y * k, z)) for q in trim] for z, k in ((.360, 1.004), (.366, .998))], "blue", caps=(False, False))
    for sx in (-1, 1):                          # casters
        for sy in (-1, 1):
            c = Vector((sx * .25, sy * .22, 0))
            p.cylinder(c + Vector((0, -.014, .036)), c + Vector((0, .014, .036)), .036, "rubber", .004)
            p.span(c + Vector((-.022, -.022, .036)), c + Vector((.022, .022, .075)), "grey", .003)
        p.cylinder((sx * .02, -.25 * sx, .075), (sx * .02, -.21 * sx, .075), .075, "rubber", .006, sides=64)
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
    """Generic process tool behind the two stands, our own design. The front faces +x, with a load opening behind each stand."""
    p = Part("process_tool")
    z = L.FLOOR
    f, y0, y1, top = -.17, -.55, 1.05, z + 2.0          # front face, sides, roof
    deep = f - .08                                      # back of the openings
    p.span((-1.30, y0, z + .10), (deep, y1, top), "white", .008)
    p.span((-1.28, y0 + .02, z), (f - .03, y1 - .02, z + .105), "dark", .004)     # kick plate
    for a, b in ((y0, y0 + .012), (y1 - .012, y1)):     # edges of the front skin
        p.span((deep - .01, a, z + .10), (f, b, top), "white", .003)
    p.span((deep - .01, y0, top - .03), (f, y1, top), "white", .006)

    # flat front panels round the openings: a grey sheet shows through the thin seams
    for za, zb, spans in ((z + .10, 0, (y0, -.15, .25, .65, y1)),
                          (0, .32, (y0, -.15)), (0, .32, (.15, .35)), (0, .32, (.65, y1)),
                          (.32, top - .03, (y0, .25, .65, y1))):
        for a, b in zip(spans, spans[1:]):
            a, b = max(a, y0 + .012), min(b, y1 - .012)
            p.span((deep, a, za), (f - .004, b, zb), "grey", 0)
            p.span((f - .006, a + .002, za + .002), (f, b - .002, zb - .002), "white", .0015)

    for c in (0, .5):                                   # load openings, 900 mm above the floor
        a, b = c - .15, c + .15
        p.span((deep, a, 0), (deep + .003, b, .32), "dark", 0)
        for lo, hi in (((a, 0), (a + .004, .32)), ((b - .004, 0), (b, .32)), ((a, 0), (b, .004)), ((a, .316), (b, .32))):
            p.span((deep, lo[0], lo[1]), (f - .002, hi[0], hi[1]), "dark", 0)
        p.span((deep + .008, c - .128, .018), (deep + .018, c + .128, .296), "panel", .003)      # closed shutter
        for k in range(1, 4):
            h = .018 + k * .0695
            p.span((deep + .017, c - .122, h), (deep + .019, c + .122, h + .004), "grey", 0)
        p.span((deep + .018, c - .035, .040), (deep + .026, c + .035, .052), "steel", .002)
        for lo, hi in (((a - .014, -.014), (a, .334)), ((b, -.014), (b + .014, .334)),
                       ((a, -.014), (b, 0)), ((a, .32), (b, .334))):                           # frame
            p.span((f - .002, lo[0], lo[1]), (f + .003, hi[0], hi[1]), "steel", .001)

    p.span((f - .001, y0 + .014, .385), (f + .002, y1 - .014, .415), "blue", 0)
    h = z + 1.45                                        # screen
    p.span((f - .002, .72, h - .10), (f + .003, .98, h + .10), "dark", .002)
    p.span((f + .002, .735, h - .085), (f + .004, .965, h + .085), "screen", 0)
    for i in range(4):
        p.span((f + .003, .750, h + .050 - i * .032), (f + .0045, .830 + .035 * (i % 3), h + .060 - i * .032),
               ("green", "blue", "blue", "panel")[i], 0)
    p.cylinder((f - .002, .85, .22), (f + .002, .85, .22), .034, "yellow", .001, sides=32)     # emergency stop
    p.cylinder((f + .001, .85, .22), (f + .005, .85, .22), .020, "red", .0015, sides=32)
    for y in (-.47, .72):                               # vents low down
        for i in range(9):
            v = z + .17 + i * .022
            p.span((f - .001, y, v), (f + .002, y + .25, v + .009), "grey", 0)
    x, y = -.30, .95                                    # signal tower
    p.cylinder((x, y, top), (x, y, top + .09), .010, "steel", .001, sides=16)
    for i, col in enumerate(("lamp_green", "lamp_amber", "lamp_red")):
        p.cylinder((x, y, top + .09 + i * .055), (x, y, top + .142 + i * .055), .028, col, .003, sides=32)
    p.cylinder((x, y, top + .254), (x, y, top + .268), .030, "dark", .003, sides=32)
    return p.finish()


def shelf_box():
    """A closed lot box for the rack: same outline as lotbox_base and lotbox_lid, far fewer faces."""
    p = Part("shelf_box")
    bottom, edge, top = _box_rings(side=8, corner=3)
    zt = L.BOX_H - .010
    p.loft([[Vector((q.x, q.y, 0)) for q in bottom], edge], "boxbase", caps=(True, False))
    p.loft([edge, [Vector((q.x, q.y, zt)) for q in top]], "boxlid", caps=(False, True))
    _bead(p, edge, -.006, .005, "boxbase")
    p.cylinder((0, 0, zt), (0, 0, L.BOX_H), .023, "boxlid", .001, sides=20)
    for s in (-1, 1):
        p.span((s * .046, -.098, zt - .001), (s * .110, .098, L.BOX_H - .003), "boxlid", .002)   # lid pads
        p.span((s * .058, -.136, .040), (s * .080, -.120, .064), "dark", .001)                    # latches
        p.span((s * .058, -.140, .056), (s * .080, -.132, .106), "steel", .001)
    return p


def rack():
    """Storage rack for closed lot boxes, open towards +x."""
    p = Part("rack")
    z = L.FLOOR
    x0, x1, y0, y1, top = -.72, -.17, -.50, 1.00, z + 1.95
    for y in (y0, .23, y1 - .04):               # posts and feet
        for x in (x0, x1 - .04):
            p.span((x, y, z + .045), (x + .04, y + .04, top - .05), "white", .008)
            p.cylinder((x + .02, y + .02, z), (x + .02, y + .02, z + .012), .020, "rubber", .002, sides=20)
            p.cylinder((x + .02, y + .02, z + .010), (x + .02, y + .02, z + .048), .011, "steel", 0, sides=12)
    p.span((x0, y0, top - .06), (x1 - .004, y1, top), "white", .012)                      # top
    p.span((x0 + .002, y0 + .03, z + .07), (x0 + .018, y1 - .03, top - .05), "dark", .002)   # back panel
    for y in (y0 + .008, y1 - .032):            # side rails tie the posts together
        for h in (z + .07, top - .10):
            p.span((x0 + .03, y, h), (x1 - .03, y + .024, h + .03), "white", .004)
    shelves = [z + h for h in (.24, .66, 1.08, 1.50)]                             # top face of each
    places = (-.2875, .0575, .4425, .7875)
    for h in shelves:
        p.span((x0 + .015, y0 + .015, h - .018), (x1 - .012, y1 - .015, h), "alu", .002)
        p.span((x1 - .018, y0 + .04, h - .030), (x1 - .006, y1 - .04, h + .004), "steel", .002)   # front lip
        for y in places:                        # one label per place
            p.span((x1 - .007, y - .045, h - .025), (x1 - .003, y + .045, h - .003), "white", 0)
            p.span((x1 - .004, y - .034, h - .018), (x1 - .002, y + .020, h - .010), "dark", 0)
    p.span((x1 - .005, y0 + .06, top - .042), (x1, y1 - .06, top - .022), "blue", 0)
    box = shelf_box()
    turn = Matrix.Rotation(math.pi / 2, 4, "Z")                                   # latch side to the front
    for k, n in ((0, 0), (0, 1), (0, 3), (1, 0), (1, 2), (1, 3), (2, 1), (2, 2), (3, 0), (3, 3)):
        p.join(box, Matrix.Translation((-.38, places[n], shelves[k])) @ turn)
    box.bm.free()
    return p.finish()


WEST, EAST, SOUTH, NORTH = -3.5, 6.95, -4.55, 1.95       # inside faces of the room's walls
CORNER = -2.25                       # y where the bays end and the main aisle begins


def tool_front(p, x, out, y, wide):
    """A plain neighbouring tool, 0.73 m deep. Its front is at x and faces +x (out = 1) or -x (out = -1)."""
    z = L.FLOOR
    at = lambda depth: x - out * depth                                            # so many metres behind the front
    span = lambda d0, d1, y0, y1, z0, z1, mat, r: p.span((min(at(d0), at(d1)), y0, z + z0), (max(at(d0), at(d1)), y1, z + z1), mat, r)
    span(0, .73, y, y + wide, .08, 1.95, "panel", .010)
    span(.03, .70, y + .02, y + wide - .02, 0, .085, "dark", .004)
    span(-.008, .002, y + .12, y + wide - .12, .95, 1.65, "glass", .006)
    span(-.010, .002, y + .20, y + .48, .66, .84, "screen", .004)
    for k, col in enumerate(("green", "yellow", "red")):
        p.cylinder((at(.20), y + .2, z + 1.96 + k * .055), (at(.20), y + .2, z + 2.012 + k * .055), .024, col, .003, sides=24)


def between_bays():
    """Two rows of tools, back to back, with the service corridor between them closed off."""
    p, z, top = Part("between_bays"), L.FLOOR, L.FLOOR + 2.75
    for k in range(4):
        y = CORNER + k * 1.05
        tool_front(p, 2.55, -1, y, 1.0)
        tool_front(p, 4.35, 1, y, 1.0)
    p.span((3.30, CORNER, z), (3.60, NORTH, top), "white", .004)
    return p.finish()


def next_tool():
    """The tool beside ours, and the walls that close off the service corridor behind both."""
    p, z, top = Part("next_tool"), L.FLOOR, L.FLOOR + 2.75
    tool_front(p, -.17, 1, CORNER, 1.62)
    p.span((-1.40, CORNER, z), (-1.35, NORTH, top), "white", .004)
    p.span((WEST, CORNER, z), (-1.40, CORNER + .05, top), "white", .004)
    return p.finish()


def room():
    """Cleanroom shell: raised floor and wall panels. Two bays open onto a main aisle, which has windows for visitors."""
    p, z, top = Part("room"), L.FLOOR, L.FLOOR + 2.75
    tile = .60
    for i in range(-6, 12):
        for j in range(-8, 4):
            a, b = i * tile + .1, j * tile + .02
            p.span((a + .0015, b + .0015, z - .03), (a + tile - .0015, b + tile - .0015, z), "floor", .002)
    p.span((WEST - .1, SOUTH - .3, z - .06), (EAST + .4, NORTH + .5, z - .031), "dark", 0)
    for i in range(9):
        a, b = WEST + i * 1.2 + .003, min(WEST + (i + 1) * 1.2, EAST) - .003
        p.span((a, NORTH, z), (b, NORTH + .05, top), "white", .004)
        p.span((a, SOUTH - .05, z), (b, SOUTH, top), "white", .004)
        p.span((a + .15, SOUTH - .01, z + 1.0), (b - .15, SOUTH + .006, z + 1.9), "glass", .004)
    for i in range(6):
        a, b = SOUTH + i * 1.1 + .003, min(SOUTH + (i + 1) * 1.1, NORTH) - .003
        p.span((WEST - .05, a, z), (WEST, b, top), "white", .004)
        p.span((EAST, a, z), (EAST + .05, b, top), "white", .004)
    # floor marking round the robot's two parking places: at the stands and at the storage rack
    for x, y in (L.ROBOT[:2], L.RACK[:2]):
        for a, b in (((-.52, -.56), (.52, -.50)), ((-.52, .50), (.52, .56)), ((-.52, -.56), (-.46, .56)), ((.46, -.56), (.52, .56))):
            p.span((x + a[0], y + a[1], z), (x + b[0], y + b[1], z + .0012), "yellow", 0)
    return p.finish()


def ceiling():
    """Filters and light strips. A part of its own, so that a camera can look in from above."""
    p, top = Part("ceiling"), L.FLOOR + 2.75
    for i in range(-3, 6):
        for j in range(-4, 2):
            p.span((i * 1.2 + .03, j * 1.2 + .03, top), (i * 1.2 + 1.17, j * 1.2 + 1.17, top + .02), "panel", .004)
        p.span((i * 1.2 - .06, SOUTH + .1, top - .012), (i * 1.2 + .06, NORTH - .1, top - .002), "light", .001)
    return p.finish()


ALL = [cassette, fork, mount, base, housing, turntable, pedestal, lotbox_base, lotbox_lid, opener,
       stands, process_tool, next_tool, between_bays, rack, room, ceiling]
