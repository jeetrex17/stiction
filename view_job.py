"""Video of a recorded job, drawn by Genesis at double speed:  python view_job.py runs/job_accel2.5_other2_mu0.3.npy
Add  --still SECONDS  for one picture. Positions come from the recording. Nothing is simulated again."""
import argparse
import os
import subprocess
import numpy as np
import genesis as gs
from cell import arm, layout as L, looks
from job import Job

p = argparse.ArgumentParser()
p.add_argument("file")
p.add_argument("--still", type=float)
a = p.parse_args()
log = np.load(a.file)
number = lambda word: float(a.file.split(word)[1].split("_")[0])
job = Job(number("accel"), number("other"))
SPEED, FPS = 2, 30

gs.init(backend=gs.cpu, precision="64", logging_level="error")
scene = gs.Scene(show_viewer=False, vis_options=gs.options.VisOptions(
    ambient_light=(.28, .28, .30), shadow=False, background_color=(.8, .83, .86),
    lights=[dict(type="directional", dir=v, color=(1, 1, 1), intensity=i)
            for v, i in [((.3, .5, -1), 3.0), ((.9, .3, -.3), 1.8), ((-.3, .9, -.4), 1.4)]]))


def add(file, T=np.eye(4)):
    return scene.add_entity(gs.morphs.Mesh(file=file, pos=T[:3, 3], quat=looks.quat(T), fixed=True,
                                           collision=False, file_meshes_are_zup=True))


def put(thing, T):
    thing.set_pos(T[:3, 3]), thing.set_quat(looks.quat(T))


robot = looks.Arm()
cell = [add(file, T) for _, file, T in looks.static(tool=False)]
joints = [add(file, T) for _, file, T in robot.at(L.START)]
fork, mount = add(looks.mesh("fork")), add(looks.mesh("mount"))
cassettes = [add(looks.mesh("cassette")) for _ in range(4)]
size = (1600, 900) if a.still else (1280, 720)
camera = scene.add_camera(res=size, pos=(-1.75, -1.95, 1.20), lookat=(.38, .18, .24), fov=43)
scene.build()


def draw(row):
    t = np.array(row[0])
    for thing, (_, _, T) in zip(cell, looks.static(L.LID_OPEN * float(job.open(t)), row[19], tool=False)):
        put(thing, T)
    for thing, (_, _, T) in zip(joints, robot.at(row[13:19])):
        put(thing, T)
    held = np.eye(4)
    held[:3, 3], held[:3, :3] = row[1:4], row[4:13].reshape(3, 3)
    put(fork, held), put(mount, held)
    for n, c in enumerate(cassettes):
        c.set_pos(row[20 + 7 * n:23 + 7 * n]), c.set_quat(row[23 + 7 * n:27 + 7 * n])
    scene.visualizer.update_visual_states()
    return np.asarray(camera.render(force_render=True)[0], dtype=np.uint8)[..., :3]


out = "runs/" + os.path.basename(a.file).replace(".npy", "")
if a.still is not None:
    from PIL import Image
    Image.fromarray(draw(log[np.searchsorted(log[:, 0], a.still)])).save(out + ".png")
else:
    video = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "%dx%d" % size,
                              "-r", str(FPS), "-i", "-", "-pix_fmt", "yuv420p", out + ".mp4"], stdin=subprocess.PIPE)
    for row in log[::round(SPEED / FPS / (log[1, 0] - log[0, 0]))]:
        video.stdin.write(draw(row).tobytes())
    video.stdin.close()
    video.wait()
