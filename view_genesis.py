"""Show a recorded run inside the full cell, drawn by Genesis:  python view_genesis.py runs/X.csv [still]
Positions come from the recording. Nothing is simulated again."""
import subprocess
import sys
import numpy as np
import genesis as gs
from cell import looks

path, still = sys.argv[1], len(sys.argv) > 2
log = np.loadtxt(path, delimiter=",", skiprows=1)
gs.init(backend=gs.cpu, precision="64", logging_level="error")
scene = gs.Scene(show_viewer=False, vis_options=gs.options.VisOptions(
    ambient_light=(.28, .28, .30), shadow=False, background_color=(.8, .83, .86),
    lights=[dict(type="directional", dir=v, color=(1, 1, 1), intensity=i)
            for v, i in [((.3, .5, -1), 3.0), ((.9, .3, -.3), 1.8), ((-.3, .9, -.4), 1.4)]]))


def add(file, T=np.eye(4)):
    return scene.add_entity(gs.morphs.Mesh(file=file, pos=T[:3, 3], quat=looks.quat(T), fixed=True,
                                           collision=False, file_meshes_are_zup=True))


for _, file, T in looks.static(tool=False):
    add(file, T)
robot = looks.Arm()
joints = [add(file, T) for _, file, T in robot.poses(*log[0, 1:3])]
fork, mount, cassette = [add(looks.mesh(n)) for n in ("fork", "mount", "cassette")]
size = (1600, 900) if still else (1280, 720)
camera = scene.add_camera(res=size, pos=(-1.62, -1.46, .82), lookat=(.24, .14, .12), fov=36)
scene.build()


def draw(row):
    held = np.eye(4)
    held[:3, 3] = 0, row[1], row[2]
    poses = robot.poses(row[1], row[2])
    if len(row) > 10:                    # recorded with the real arm: show its true, shaking pose
        held[0, 3], held[:3, :3] = row[10], row[11:20].reshape(3, 3)
        poses = robot.at(row[20:26])
    for e, (_, _, T) in zip(joints, poses):
        e.set_pos(T[:3, 3]), e.set_quat(looks.quat(T))
    for e in (fork, mount):
        e.set_pos(held[:3, 3]), e.set_quat(looks.quat(held))
    cassette.set_pos(row[3:6]), cassette.set_quat(row[6:10])
    scene.visualizer.update_visual_states()
    return np.asarray(camera.render(force_render=True)[0], dtype=np.uint8)[..., :3]


if still:
    from PIL import Image
    Image.fromarray(draw(log[int(len(log) * .55)])).save("docs/genesis.png")
else:
    video = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "%dx%d" % size,
                              "-r", "30", "-i", "-", "-pix_fmt", "yuv420p", path.replace(".csv", "_cell_genesis.mp4")],
                             stdin=subprocess.PIPE)
    for row in log[::round(1 / 30 / (log[1, 0] - log[0, 0]))]:
        video.stdin.write(draw(row).tobytes())
    video.stdin.close()
    video.wait()
