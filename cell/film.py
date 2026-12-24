"""Realistic pictures and video of a recorded trip or job, drawn by Blender. Nothing is simulated again.
  Blender -b --factory-startup -P cell/film.py -- runs/FILE.npy still NAME SECONDS VIEW
  Blender -b --factory-startup -P cell/film.py -- runs/FILE.npy frames FOLDER VIEW START END SPEED     one shot of a video, 24 pictures a second
Views are listed in VIEWS. "tool" and "landing" look out from inside the tool, so the tool itself is hidden.
"boxes" rides along with the robot and hides the lids, to show the cassettes inside."""
import os
import sys
import bpy
import numpy as np
from mathutils import Matrix

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm
import layout as L
import looks
from scene import Cell, area, camera, dress, settings, video_settings

QUICK = os.environ.get("QUICK")
VIEWS = {   # camera position, look at, lens, hidden parts, rides on the robot?
    "aisle": ((2.20, 1.75, 1.45), (.72, -1.10, .02), 22, (), False),
    "dock": ((2.10, -2.45, 1.35), (.36, .20, .12), 25, (), False),
    "tool": ((-1.62, -1.92, 1.05), (.30, .18, .20), 26, ("process_tool",), False),
    "landing": ((-.95, -.55, .62), (.02, .38, .12), 38, ("process_tool",), False),
    "boxes": ((-1.05, -.95, 1.95), (-.02, -.04, 1.03), 45, ("lotbox_lid", "opener", "process_tool"), True),
}

class Film:
    def __init__(self, file, video):
        self.log = np.load(file)
        self.c = Cell()
        one = self.c.o.pop("cassette")
        self.cassettes = [one] + [one.copy() for _ in range(3)]
        for o in self.cassettes[1:]:
            bpy.context.scene.collection.objects.link(o)
        for at, to, size, watts, colour in (                       # soft light over the whole bay
                ((1.1, -1.6, 1.80), (1.1, -1.6, 0), (2.6, 3.0), 95, (1, .98, .95)), ((1.2, .6, 1.80), (.6, .3, 0), (2.4, 2.0), 75, (1, .98, .95)),
                ((-1.6, -1.6, 1.75), (0, 0, 0), (1.6, 1.0), 45, (1, .98, .95)), ((2.3, 1.2, 1.3), (.6, 0, 0), (1.0, 1.2), 22, (.85, .93, 1))):
            area(at, to, size, watts, colour)
        if video:
            video_settings((1280, 720))
        else:
            dress()
            settings((960, 540) if QUICK else (1600, 900), 24 if QUICK else 128)
        bpy.context.scene.view_settings.exposure = .1 if video else -.55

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
        base = row[55:58] if len(row) > 55 else looks.PARKED
        lid = row[58] if len(row) > 58 else 0
        if self.rides:
            bpy.context.scene.camera.matrix_world = Matrix(looks.robot_pose(base).tolist()) @ self.eye
        places = [(n.removeprefix("look_"), T) for n, _, T in looks.static(L.LID_OPEN * float(lid), row[19], base)]
        places += [(n, T) for n, _, T in self.c.robot.at(row[13:19], base)]
        fork = np.eye(4)
        fork[:3, 3], fork[:3, :3] = row[1:4], row[4:13].reshape(3, 3)
        for name, T in places + [("fork", fork), ("mount", fork)]:
            self.c.o[name].matrix_world = Matrix(np.asarray(T).tolist())
        for n, o in enumerate(self.cassettes):
            T = np.eye(4)
            T[:3, 3], T[:3, :3] = row[20 + 7 * n:23 + 7 * n], looks.rotation(row[23 + 7 * n:27 + 7 * n])
            o.matrix_world = Matrix(T.tolist())

    def save(self, path):
        bpy.context.scene.render.filepath = path
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    file, what, *rest = sys.argv[sys.argv.index("--") + 1:]
    film = Film(file, what == "frames")
    if what == "still":
        for name, seconds, view in zip(rest[::3], rest[1::3], rest[2::3]):
            film.view(view)
            film.pose(float(seconds))
            film.save(os.path.abspath(name))
    else:
        folder, view, start, end, speed = rest[0], rest[1], *map(float, rest[2:5])
        film.view(view)
        for i, t in enumerate(np.arange(start, end, speed / 24)):
            path = os.path.abspath(f"{folder}/{i:05d}.png")
            if not os.path.exists(path):
                film.pose(t)
                film.save(path)
    print("DONE", *rest[:2])
