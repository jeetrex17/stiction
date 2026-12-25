"""Realistic pictures and video of a recorded trip or job, drawn by Blender. Nothing is simulated again.
  Blender -b --factory-startup -P cell/film.py -- runs/FILE.npy still NAME SECONDS VIEW
  Blender -b --factory-startup -P cell/film.py -- runs/FILE.npy frames FOLDER VIEW START END SPEED     one shot of a video, 24 pictures a second
Add WIDTH HEIGHT at the end for another size than 1280 by 720.
Views are listed in cell/looks.py. "tool", "carry", "landing", "lid" and "under" look out from inside the tool,
so the tool itself is hidden.
"boxes" rides along with the robot and hides the lids, to show the cassettes inside."""
import os
import sys
import bpy
import numpy as np
from mathutils import Matrix

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import looks
from looks import VIEWS
from scene import Cell, area, camera, dress, settings, video_settings

QUICK = os.environ.get("QUICK")


class Film:
    def __init__(self, file, video, pixels=(1280, 720)):
        self.log = np.load(file)
        self.c = Cell()
        one = self.c.o.pop("cassette")
        for n in range(4):
            self.c.o[f"cassette_{n}"] = o = one if n == 0 else one.copy()
            if n:
                bpy.context.scene.collection.objects.link(o)
        for at, to, size, watts, colour in (                       # soft light over the whole bay
                ((1.1, -1.2, 1.80), (1.1, -1.2, 0), (2.4, 2.2), 70, (1, .98, .95)), ((1.2, .6, 1.80), (.6, .3, 0), (2.4, 2.0), 75, (1, .98, .95)),
                ((-1.6, -1.6, 1.75), (0, 0, 0), (1.6, 1.0), 45, (1, .98, .95)), ((2.3, 1.2, 1.3), (.6, 0, 0), (1.0, 1.2), 22, (.85, .93, 1)),
                ((2.6, -3.4, 1.80), (2.6, -3.4, 0), (7.0, 1.6), 150, (1, .98, .95)), ((5.3, -.2, 1.80), (5.3, -.2, 0), (1.5, 3.6), 85, (1, .98, .95))):
            area(at, to, size, watts, colour)
        if video:
            video_settings(pixels)
        else:
            dress()
            settings((960, 540) if QUICK else (1600, 900), 24 if QUICK else 128)
        bpy.context.scene.view_settings.exposure = .1 if video else -.8

    def view(self, name):
        at, to, lens, hidden, self.rides = VIEWS[name]
        for o in [o for o in bpy.data.objects if o.type == "CAMERA"]:
            bpy.data.objects.remove(o)
        camera(at, to, lens)
        bpy.context.view_layer.update()
        self.eye = bpy.context.scene.camera.matrix_world.copy()
        for part, o in self.c.o.items():
            o.hide_render = part.startswith(hidden) if hidden else False

    def pose(self, t):
        """Put everything where it was at time t."""
        row = self.log[min(np.searchsorted(self.log[:, 0], t), len(self.log) - 1)]
        if self.rides:
            bpy.context.scene.camera.matrix_world = Matrix(looks.robot_pose(looks.base_of(row)).tolist()) @ self.eye
        for name, _, T in looks.snapshot(row):
            self.c.o[name].matrix_world = Matrix(np.asarray(T).tolist())

    def save(self, path):
        bpy.context.scene.render.filepath = path
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    file, what, *rest = sys.argv[sys.argv.index("--") + 1:]
    film = Film(file, what == "frames", tuple(map(int, rest[5:7])) if what == "frames" and len(rest) > 5 else (1280, 720))
    if what == "still":
        for name, seconds, view in zip(rest[::3], rest[1::3], rest[2::3]):
            film.view(view)
            film.pose(float(seconds))
            film.save(os.path.abspath(name))
    else:
        folder, view, start, end, speed = rest[0], rest[1], *map(float, rest[2:5])
        film.view(view)
        for i, t in enumerate(np.arange(start, end, speed / 24)):
            film.pose(t)
            film.save(os.path.abspath(f"{folder}/{i:05d}.png"))
    print("DONE", *rest[:2])
