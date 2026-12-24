"""Put the parts together, pose them, and light them. Used by render.py."""
import math
import os
import sys
import bpy
from mathutils import Matrix, Vector

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, here)
import arm
import looks
import parts
import shapes

shapes.MATERIALS["floor"] = ((.50, .52, .54), 0.0, .30, 1)


def shift(x, y, z):
    return Matrix.Translation((x, y, z))


class Cell:
    """Every part in its place. fork() moves the fork, its mount and the arm together."""
    def __init__(self, only=None):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        self.robot = looks.Arm()
        wanted = lambda part: only is None or part in only
        self.o = {n: getattr(parts, n)() for n in ("cassette", "fork", "mount") if wanted(n)}
        made = {}                                   # repeated parts share one mesh
        for name, file, T in looks.static():
            part = os.path.basename(file)[:-4]
            if not wanted(part):
                continue
            if part in made:
                o = made[part].copy()
                bpy.context.scene.collection.objects.link(o)
            else:
                o = made[part] = getattr(parts, part)()
            o.matrix_world = Matrix(T.tolist())
            self.o[name.removeprefix("look_")] = o
        if only is None or "arm" in only:
            for name in arm.MESHES:
                self.o["arm_" + name] = self._load(name)

    def _load(self, name):
        before = set(bpy.data.objects)
        bpy.ops.import_scene.gltf(filepath=f"{here}/meshes/arm_{name}.glb")
        new = [o for o in bpy.data.objects if o not in before]
        meshes = [o for o in new if o.type == "MESH"]
        bpy.ops.object.select_all(action="DESELECT")
        for o in meshes:
            o.data.transform(o.matrix_world)
            o.parent, o.matrix_world = None, Matrix()
            o.data.transform(Matrix.Rotation(-math.pi / 2, 4, "X"))    # undo the importer's y-up turn
            o.data.shade_smooth()
            o.data.set_sharp_from_angle(angle=math.radians(35))
            o.select_set(True)
        for o in new:
            if o.type != "MESH":
                bpy.data.objects.remove(o)
        bpy.context.view_layer.objects.active = meshes[0]
        bpy.ops.object.join()
        meshes[0].name = "arm_" + name
        return meshes[0]

    def fork(self, y, z, x=0):
        for name in ("fork", "mount"):
            self.o[name].matrix_world = shift(x, y, z)
        if "arm_base" in self.o:
            for name, _, T in self.robot.poses(y, z, x):
                self.o[name].matrix_world = Matrix(T.tolist())
        bpy.context.view_layer.update()
        return self.robot.error if "arm_base" in self.o else 0


def dress():
    """Surface detail for the renders only: faint roughness variation and fine grain."""
    for m in bpy.data.materials:
        if not m.use_nodes or m.name in ("light", "wafer", "glass", "screen"):
            continue
        t = m.node_tree
        b = t.nodes.get("Principled BSDF")
        if not b:
            continue
        rough = b.inputs["Roughness"].default_value
        co, big, fine = t.nodes.new("ShaderNodeTexCoord"), t.nodes.new("ShaderNodeTexNoise"), t.nodes.new("ShaderNodeTexNoise")
        big.inputs["Scale"].default_value, big.inputs["Detail"].default_value = 9, 6
        fine.inputs["Scale"].default_value = 900
        spread, bump = t.nodes.new("ShaderNodeMapRange"), t.nodes.new("ShaderNodeBump")
        spread.inputs["To Min"].default_value, spread.inputs["To Max"].default_value = rough * .75, min(1, rough * 1.3)
        bump.inputs["Strength"].default_value, bump.inputs["Distance"].default_value = .06, .0004
        t.links.new(co.outputs["Object"], big.inputs["Vector"])
        t.links.new(co.outputs["Object"], fine.inputs["Vector"])
        t.links.new(big.outputs["Fac"], spread.inputs["Value"])
        t.links.new(spread.outputs["Result"], b.inputs["Roughness"])
        t.links.new(fine.outputs["Fac"], bump.inputs["Height"])
        t.links.new(bump.outputs["Normal"], b.inputs["Normal"])
        if m.name == "floor":                   # perforated raised-floor tiles: 9 mm holes every 25 mm
            grid, frac, off, size, hole, mix = [t.nodes.new(n) for n in (
                "ShaderNodeVectorMath", "ShaderNodeVectorMath", "ShaderNodeVectorMath", "ShaderNodeVectorMath",
                "ShaderNodeMath", "ShaderNodeMix")]
            grid.operation, frac.operation, off.operation, size.operation = "MULTIPLY", "FRACTION", "ADD", "LENGTH"
            grid.inputs[1].default_value, off.inputs[1].default_value = (40, 40, 0), (-.5, -.5, 0)
            hole.operation, hole.inputs[1].default_value = "LESS_THAN", .18
            mix.data_type = "RGBA"
            mix.inputs["A"].default_value, mix.inputs["B"].default_value = (.50, .52, .54, 1), (.03, .03, .035, 1)
            for a, z in ((co.outputs["Object"], grid.inputs[0]), (grid.outputs[0], frac.inputs[0]), (frac.outputs[0], off.inputs[0]),
                         (off.outputs[0], size.inputs[0]), (size.outputs["Value"], hole.inputs[0]),
                         (hole.outputs[0], mix.inputs["Factor"]), (mix.outputs["Result"], b.inputs["Base Color"])):
                t.links.new(a, z)


def area(at, to, size, watts, colour=(1, .98, .95)):
    light = bpy.data.lights.new("area", "AREA")
    light.shape, light.size, light.size_y = "RECTANGLE", *size
    light.energy, light.color = watts, colour
    o = bpy.data.objects.new("area", light)
    o.location = at
    o.rotation_euler = (Vector(to) - Vector(at)).to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.collection.objects.link(o)


def camera(at, to, lens=50):
    cam = bpy.data.cameras.new("cam")
    cam.lens = lens
    o = bpy.data.objects.new("cam", cam)
    o.location = at
    o.rotation_euler = (Vector(to) - Vector(at)).to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.collection.objects.link(o)
    bpy.context.scene.camera = o


def settings(size, samples, studio=False):
    s = bpy.context.scene
    s.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "METAL"
    prefs.get_devices()
    for dev in prefs.devices:
        dev.use = dev.type == "METAL"
    s.cycles.device = "GPU"
    s.cycles.samples, s.cycles.use_denoising = samples, True
    s.cycles.max_bounces = 6
    s.render.resolution_x, s.render.resolution_y = size
    s.view_settings.view_transform = "AgX"
    s.view_settings.look = "AgX - Medium High Contrast"
    s.world = s.world or bpy.data.worlds.new("w")
    s.world.use_nodes = True
    s.world.node_tree.nodes["Background"].inputs[0].default_value = (.85, .9, 1, 1)
    s.world.node_tree.nodes["Background"].inputs[1].default_value = .55 if studio else .15


def video_settings(size, samples=32):
    """Blender's quick renderer, about one second a picture. Good enough for video."""
    settings(size, 1)
    s = bpy.context.scene
    s.render.engine = "BLENDER_EEVEE"
    s.eevee.taa_render_samples = samples
    s.eevee.use_raytracing = True
