"""Small modelling kit on top of Blender's bmesh. A Part collects shapes with materials."""
import math
import bmesh
import bpy
from mathutils import Matrix, Vector

MATERIALS = {   # name: (linear RGB, metallic, roughness, alpha)
    "white":    ((.78, .80, .82), 0.0, .38, 1), "panel":    ((.62, .65, .68), 0.0, .45, 1),
    "grey":     ((.23, .25, .27), 0.0, .45, 1), "dark":     ((.030, .033, .038), 0.0, .50, 1),
    "rubber":   ((.012, .012, .013), 0.0, .85, 1), "steel":  ((.58, .59, .60), 1.0, .28, 1),
    "alu":      ((.72, .73, .74), 1.0, .36, 1), "fork":     ((.90, .22, .015), 0.0, .42, 1),
    "cassette": ((.74, .72, .64), 0.0, .35, 1),
    "wafer":    ((.36, .33, .42), 1.0, .07, 1), "boxbase":  ((.050, .075, .100), 0.0, .42, 1),
    "boxlid":   ((.42, .49, .55), 0.0, .30, 1), "holder":   ((.075, .080, .085), 0.0, .55, 1),
    "screen":   ((.01, .05, .09), 0.0, .10, 1), "red":      ((.65, .015, .010), 0.0, .35, 1),
    "yellow":   ((.85, .52, .010), 0.0, .50, 1), "green":   ((.02, .50, .10), 0.0, .35, 1),
    "blue":     ((.010, .15, .60), 0.0, .35, 1), "glass":   ((.05, .07, .08), 0.0, .06, 1),
    "ur_blue":  ((.20, .43, .62), 0.0, .40, 1), "light":    ((1, 1, 1), 0.0, .5, 1),
    "lamp_red": ((.16, .012, .010), 0.0, .25, 1), "lamp_amber": ((.22, .12, .008), 0.0, .25, 1),
    "lamp_green": ((.05, .80, .16), 0.0, .25, 1),
}


def material(name):
    m = bpy.data.materials.get(name)
    if m:
        return m
    rgb, metal, rough, alpha = MATERIALS[name]
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*rgb, 1)
    b.inputs["Metallic"].default_value = metal
    b.inputs["Roughness"].default_value = rough
    if name == "light":
        b.inputs["Emission Color"].default_value = (1, .98, .95, 1)
        b.inputs["Emission Strength"].default_value = 6
    if name == "lamp_green":                    # the one lamp of the signal tower that is on
        b.inputs["Emission Color"].default_value = (*rgb, 1)
        b.inputs["Emission Strength"].default_value = 2
    m.diffuse_color = (*rgb, 1)
    return m


def round_rect(w, l, r, side=14, corner=6):
    """Points round a rounded rectangle, anticlockwise. Same count for every size."""
    pts = []
    for k, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
        c = Vector((sx * (w / 2 - r), sy * (l / 2 - r)))
        arc = [c + r * Vector((math.cos(a), math.sin(a)))
               for a in [math.pi / 2 * (k + i / corner) for i in range(corner + 1)]]
        if pts:
            a, b = pts[-1], arc[0]
            pts += [a.lerp(b, i / side) for i in range(1, side)]
        pts += arc
    a, b = pts[-1], pts[0]
    return pts + [a.lerp(b, i / side) for i in range(1, side)]


class Part:
    def __init__(self, name):
        self.name, self.bm, self.slots = name, bmesh.new(), []

    def _add(self, bm, mat, bevel=0, where=None, segments=2):
        if bevel:
            sharp = [e for e in bm.edges if len(e.link_faces) == 2 and e.calc_face_angle(0) > .5]
            bmesh.ops.bevel(bm, geom=sharp, offset=bevel, segments=segments, profile=.5,
                            affect="EDGES", clamp_overlap=True)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        if mat not in self.slots:
            self.slots.append(mat)
        for f in bm.faces:
            f.material_index = self.slots.index(mat)
        if where:
            bm.transform(where)
        tmp = bpy.data.meshes.new("tmp")
        bm.to_mesh(tmp)
        self.bm.from_mesh(tmp)
        bpy.data.meshes.remove(tmp)
        bm.free()

    def box(self, centre, size, mat, bevel=.002, turn=None):
        bm = bmesh.new()
        bmesh.ops.create_cube(bm, size=1)
        bm.transform(Matrix.Diagonal((*size, 1)))
        self._add(bm, mat, bevel, Matrix.Translation(centre) @ (turn or Matrix()))

    def span(self, lo, hi, mat, bevel=.002):
        """Box given by two opposite corners."""
        self.box([(a + b) / 2 for a, b in zip(lo, hi)], [abs(b - a) for a, b in zip(lo, hi)], mat, bevel)

    def cylinder(self, a, b, r, mat, bevel=.001, r2=None, sides=48):
        a, b = Vector(a), Vector(b)
        bm = bmesh.new()
        bmesh.ops.create_cone(bm, cap_ends=True, segments=sides, radius1=r, radius2=r if r2 is None else r2,
                              depth=(b - a).length)
        self._add(bm, mat, bevel, Matrix.Translation((a + b) / 2) @ (b - a).to_track_quat("Z", "Y").to_matrix().to_4x4())

    def extrude(self, outline, lo, hi, mat, bevel=.0015, axis="z"):
        """Extrude a flat outline. axis z: points are (x, y). axis x: (y, z). axis y: (x, z)."""
        put = {"z": lambda p, h: (p[0], p[1], h), "x": lambda p, h: (h, p[0], p[1]),
               "y": lambda p, h: (p[0], h, p[1])}[axis]
        bm = bmesh.new()
        low, high = [[bm.verts.new(put(p, h)) for p in outline] for h in (lo, hi)]
        bm.faces.new(low), bm.faces.new(high)
        for i in range(len(outline)):
            j = (i + 1) % len(outline)
            bm.faces.new((low[i], low[j], high[j], high[i]))
        self._add(bm, mat, bevel)

    def loft(self, rings, mat, closed=True, caps=(True, True), loop=False):
        """Skin through rings of points. loop joins the last ring back to the first."""
        bm = bmesh.new()
        v = [[bm.verts.new(p) for p in ring] for ring in rings]
        n = len(rings[0])
        for a, b in zip(v, v[1:] + ([v[0]] if loop else [])):
            for i in range(n if closed else n - 1):
                j = (i + 1) % n
                bm.faces.new((a[i], a[j], b[j], b[i]))
        if not loop:
            if caps[0]: bm.faces.new(v[0])
            if caps[1]: bm.faces.new(v[-1])
        elif not closed:
            bm.faces.new([ring[0] for ring in v]), bm.faces.new([ring[-1] for ring in v])
        self._add(bm, mat)

    def join(self, other, where):
        """Add a moved copy of another part. The other part is left as it was."""
        tmp = bpy.data.meshes.new("tmp")
        other.bm.to_mesh(tmp)
        slot = []
        for mat in other.slots:
            if mat not in self.slots:
                self.slots.append(mat)
            slot.append(self.slots.index(mat))
        start = len(self.bm.faces)
        self.bm.from_mesh(tmp)
        bpy.data.meshes.remove(tmp)
        self.bm.faces.ensure_lookup_table()
        self.bm.verts.ensure_lookup_table()
        new = self.bm.faces[start:]
        for f in new:
            f.material_index = slot[f.material_index]
        for v in {v for f in new for v in f.verts}:
            v.co = where @ v.co

    def screw(self, at, r=.004, axis=(0, 0, 1), mat="dark"):
        at, axis = Vector(at), Vector(axis).normalized()
        self.cylinder(at - axis * .001, at + axis * .0015, r, mat, .0005, sides=20)

    def finish(self, smooth=35):
        mesh = bpy.data.meshes.new(self.name)
        self.bm.to_mesh(mesh)
        self.bm.free()
        for s in self.slots:
            mesh.materials.append(material(s))
        mesh.shade_smooth()
        mesh.set_sharp_from_angle(angle=math.radians(smooth))
        obj = bpy.data.objects.new(self.name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        return obj
