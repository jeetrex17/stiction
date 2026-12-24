"""Draw the friction test from straight above. Used by push_film.py.
  Blender -b --factory-startup -P cell/push.py -- FOLDER SLOWDOWN [ONE_TIME]
An orange patch on the floor marks where the cassette stood, so any slip shows as an orange strip."""
import os
import sys
import bpy
import numpy as np
from mathutils import Matrix

sys.path[:0] = [os.path.dirname(os.path.abspath(__file__)), os.path.dirname(os.path.dirname(os.path.abspath(__file__)))]
from check_friction import END, START, STOP, at
from design import BAR, BODY
from scene import Cell, area, camera, video_settings

SIZE = 624, 400


def paint(name, colour, glow=0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = b.inputs["Emission Color"].default_value = (*colour, 1)
    b.inputs["Roughness"].default_value, b.inputs["Emission Strength"].default_value = .6, glow
    return m


def flat(name, points, z, material):
    """A flat shape on the floor."""
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata([(x, y, z) for x, y in points], [], [range(len(points))])
    mesh.materials.append(material)
    o = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(o)
    return o


if __name__ == "__main__":
    folder, slowdown, *once = sys.argv[sys.argv.index("--") + 1:]
    cassette = Cell(only=["cassette"]).o["cassette"]
    x, y, bar = BODY[0] / 2, BODY[1] / 2, BAR[1] / 2
    out = x + BAR[0]                                     # the outline seen from above, with the side bars
    outline = [(-x, -y), (x, -y), (x, -bar), (out, -bar), (out, bar), (x, bar), (x, y), (-x, y), (-x, bar), (-out, bar), (-out, -bar), (-x, -bar)]
    flat("ground", [(-2, -2), (2, -2), (2, 2), (-2, 2)], 0, paint("ground", (.06, .07, .08)))
    flat("start", outline, .0005, paint("orange", (1, .16, .0), .9))
    plate = flat("plate", outline, .001, paint("plate", (.03, .035, .04)))      # moves along, so no orange shows through the cassette
    arrow = flat("arrow", [(-.05, -.008), (.01, -.008), (.01, -.024), (.05, 0), (.01, .024), (.01, .008), (-.05, .008)], .3, paint("white", (1, 1, 1), 1.5))
    arrow.visible_shadow = False
    area((-.5, -.7, 1.6), (0, 0, 0), (1.2, 1.2), 32)
    area((.9, .6, 1.4), (0, 0, 0), (.8, .8), 10, (.85, .93, 1))
    camera((.04, 0, 3), (.04, 0, 0))
    bpy.context.scene.camera.data.type, bpy.context.scene.camera.data.ortho_scale = "ORTHO", .42
    video_settings(SIZE)
    for engine in "square", "gazebo", "genesis":
        for degrees in 0, 45:
            path = np.load(f"runs/push_{engine}_{degrees}.npy")
            way = np.radians(degrees)
            times = [float(once[0])] if once else np.arange(START - .02, STOP, 1 / 24 / float(slowdown))
            for i, t in enumerate(times):
                cassette.matrix_world = plate.matrix_world = here = Matrix.Translation((*(at(path, t) - at(path, START)), 0))
                arrow.matrix_world, arrow.hide_render = here @ Matrix.Rotation(way, 4, "Z"), not START < t <= END
                bpy.context.scene.render.filepath = os.path.abspath(f"{folder}/{engine}_{degrees}/{i:05d}.png")
                bpy.ops.render.render(write_still=True)
