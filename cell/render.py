"""Realistic pictures of the cell.
  Blender -b --factory-startup -P render.py -- cell      the whole cell
  Blender -b --factory-startup -P render.py -- fork      close-up of the fork under the side bars
Set QUICK=1 for a small, rough version.
"""
import os
import sys
import bpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scene import Cell, area, camera, dress, settings, shift

VIEWS = {   # fork position (y, z), camera position, look at, lens
    "cell": ((.02, .03), (-1.95, -2.05, 1.15), (.34, .16, .14), 34),
    "fork": ((.20, .03), (-.60, -.40, .44), (.02, .16, .12), 44),
}
for name in sys.argv[sys.argv.index("--") + 1:]:
    (y, z), at, to, lens = VIEWS[name]
    c = Cell()
    c.fork(y, z)
    c.o["cassette"].matrix_world = shift(0, y, z)
    for part in ("process_tool", "process_tool_next"):
        c.o[part].hide_render = True                    # the camera stands inside them
    area((-1.6, -1.6, 1.75), (0, 0, 0), (1.6, 1.0), 45)
    area((.2, -.4, 1.80), (.2, -.2, 0), (2.4, 1.6), 55)
    area((-1.9, .9, 1.2), (0, .2, .1), (.8, 1.2), 14, (.85, .93, 1))
    camera(at, to, lens)
    dress()
    quick = os.environ.get("QUICK")
    settings((960, 540) if quick else (1600, 900), 32 if quick else 128)
    bpy.context.scene.render.filepath = f"{os.path.dirname(os.path.abspath(__file__))}/../docs/{name}.png"
    bpy.ops.render.render(write_still=True)
    print("DONE", name)
