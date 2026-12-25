"""The photos and moving pictures in the README, drawn by Blender from recorded trips. Nothing is simulated again.
  blender -b --factory-startup -P cell/photos.py                  all of them
  blender -b --factory-startup -P cell/photos.py -- carry slide   only these
The room is dark, with one warm lamp near the camera's side and one cool lamp behind. Set QUICK=1 for small, rough versions."""
import os
import subprocess
import sys
import tempfile
import bpy
from mathutils import Vector

sys.path[:0] = [os.path.dirname(os.path.abspath(__file__)), os.getcwd()]
import looks
from film import QUICK, Film
from scene import area
from trip import file_name

GOOD, FAST, ROUGH = file_name(), file_name(speed=1.8), file_name(accel=4.5)      # recordings
FPS = 12
TOOL = ("process_tool",)                                        # hidden, because the camera stands inside it
ABOVE = ("process_tool", "room", "ceiling", "between_bays", "lotbox_lid", "opener", "arm", "fork", "mount", "stands")
SHOTS = {   # recording, seconds (or start, end, speed for a moving picture), camera position, look at, lens, hidden parts, the camera rides on
    "carry": (GOOD, 34.4, (-.62, -.22, .60), (.09, .36, .40), 36, TOOL, None),
    "pickup": (GOOD, 28.3, (-.35, -.75, .60), (.44, .00, .27), 40, TOOL, None),
    "wafers": (GOOD, 41.9, (-.34, .08, .36), (.00, .50, .125), 47, TOOL, None),
    "placed": (GOOD, 62.9, (-.68, -.50, .34), (.10, .24, .10), 36, TOOL, None),
    "above": (GOOD, 24.4, (.70, .15, 2.40), (.70, .151, .00), 43, ABOVE, None),
    "crash": (FAST, 18.0, (-.40, -.52, .52), (.38, .02, .23), 42, TOOL, None),
    "drive": (GOOD, (.5, 22.7, 3), *looks.VIEWS["map"][:4], None),
    "transfer": (GOOD, (26.8, 40.0, 3), (-1.00, -.72, .72), (.16, .16, .19), 34, TOOL, None),
    "hit": (FAST, (16.2, 18.7, .7), (-.40, -.52, .52), (.38, .02, .23), 42, TOOL, None),
    "slide": (ROUGH, (31.1, 34.2, .7), (-.36, -.50, .46), (.00, .00, .15), 45, TOOL, "fork"),
}


def lamps(at):
    """Dim the room and point two lamps of our own at one spot: a warm one in front and a cool one behind.
    Without a spot, the room keeps its own lamps: cool at the rack and warm at the tool."""
    warm, cool = (1, .95, .88), (.55, .76, 1)
    bpy.data.materials["light"].node_tree.nodes["Principled BSDF"].inputs["Emission Strength"].default_value *= .06
    bpy.context.scene.world.node_tree.nodes["Background"].inputs[1].default_value *= .12
    for o in [o for o in bpy.data.objects if o.type == "LIGHT"]:
        if at:
            o.data.energy *= .04
        else:
            o.data.energy *= .65
            o.data.color = cool if o.location.x > 3 else warm
    if at:
        area(Vector(at) + Vector((-.7, -.5, .8)), at, (.35, .35), 20, warm)
        area(Vector(at) + Vector((.55, .9, .75)), at, (.4, .8), 32, cool)


def gif(name, pictures):
    colours = "split[a][b];[a]palettegen=stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle"
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-framerate", str(FPS), "-i", pictures, "-vf", colours,
                    "-final_delay", "120", f"docs/{name}.gif"], check=True)


def take(name):
    recording, when, at, to, lens, hidden, rides = SHOTS[name]
    moving = isinstance(when, tuple)
    film = Film(recording + ".npy", moving, (320, 180) if QUICK else (640, 360))
    looks.VIEWS[name] = at, to, lens, hidden, False
    film.view(name)
    scene, cam = bpy.context.scene, bpy.context.scene.camera
    cam.data.dof.use_dof, cam.data.dof.aperture_fstop = True, 4
    cam.data.dof.focus_distance = (Vector(to) - Vector(at)).length * .9
    scene.view_settings.exposure = 0 if moving else -.1
    scene.eevee.taa_render_samples = 128                        # fewer leave specks on bare metal
    lamps(to if name != "drive" else None)                      # the drive goes through the whole room
    if not moving:
        film.pose(when)
        scene.render.image_settings.file_format, scene.render.image_settings.quality = "JPEG", 90
        return film.save(os.path.abspath(f"docs/{name}.jpg"))
    start, end, speed = when
    with tempfile.TemporaryDirectory() as folder:
        for i in range(round((end - start) * FPS / speed)):
            film.pose(start + i * speed / FPS)
            if rides:
                cam.location = Vector(at) + film.c.o[rides].matrix_world.translation
            film.save(f"{folder}/{i:03d}.png")
        gif(name, f"{folder}/%03d.png")


for name in sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else SHOTS:
    take(name)
    print("DONE", name, flush=True)
