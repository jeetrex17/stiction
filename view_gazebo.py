"""One transfer in Gazebo with the full cell drawn round it. The arm and room are pictures and touch nothing.
  python view_gazebo.py trapezoid 0.8              saves a video in docs/
  python view_gazebo.py trapezoid 0.8 --mu 0.2     the same move with less friction
  python view_gazebo.py trapezoid 0.8 --still      one picture only
"""
import argparse
import os
import re
import subprocess
import numpy as np
from gz.math import Pose3d, Quaterniond, Vector3d
from gz.msgs.image_pb2 import Image
from gz.sim import Model, World, world_entity
from gz.transport import Node
import design as d
import run_gazebo as rg
from cell import looks
from motion import Transfer
from score import score

p = argparse.ArgumentParser()
p.add_argument("profile", choices=["trapezoid", "scurve", "quintic"])
p.add_argument("time", type=float)
p.add_argument("--mu", type=float, default=d.FRICTION)
p.add_argument("--still", action="store_true")
a = p.parse_args()
SIZE = (1600, 900) if a.still else (1280, 720)


def numbers(T):
    R = T[:3, :3]
    rpy = np.arctan2(R[2, 1], R[2, 2]), -np.arcsin(np.clip(R[2, 0], -1, 1)), np.arctan2(R[1, 0], R[0, 0])
    return " ".join(f"{v:.6g}" for v in (*T[:3, 3], *rpy))


def picture(name, file):
    return f'<visual name="{name}"><geometry><mesh><uri>file://{file}</uri></mesh></geometry></visual>'


def full_world(mu, dt):
    """Start from the tested world. Swap its plain box pictures for meshes. Collisions stay the same."""
    world = re.sub(r"<visual .*?</visual>", "", plain_world(mu, dt, PLUGINS), flags=re.S)
    world = world.replace('<model name="cassette"><link name="l">', '<model name="cassette"><link name="l">' + picture("p", looks.mesh("cassette")))
    world = world.replace('<link name="fork">', '<link name="fork">' + picture("f", looks.mesh("fork")) + picture("m", looks.mesh("mount")))
    extra = "".join(f'<model name="{n}"><static>true</static><pose>{numbers(T)}</pose><link name="l">{picture("p", f)}</link></model>'
                    for n, f, T in looks.static(tool=False))
    y, z = -Transfer.OUT, Transfer.CLEAR
    extra += "".join(f'<model name="{n}"><pose>{numbers(T)}</pose><link name="l"><gravity>false</gravity>{picture("p", f)}</link></model>'
                     for n, f, T in looks.Arm().poses(y, z))
    lamp = lambda n, p, e: (f'<light type="point" name="{n}"><pose>{p} 0 0 0</pose><diffuse>{e} {e} {e} 1</diffuse><specular>.2 .2 .2 1</specular>'
                            '<attenuation><range>12</range><constant>.6</constant><linear>.12</linear><quadratic>.03</quadratic></attenuation></light>')
    extra += lamp("a", "-1.6 -1.6 1.6", .75) + lamp("b", ".4 -.6 1.7", .5) + lamp("c", "-1.9 1.1 1.3", .35)
    look = np.array([.34, .16, .20]) - [-1.75, -1.75, 1.05]
    yaw, pitch = np.arctan2(look[1], look[0]), -np.arctan2(look[2], np.hypot(*look[:2]))
    extra += (f'<scene><ambient>.55 .55 .57 1</ambient><background>.8 .83 .86 1</background></scene>'
              f'<model name="cam"><static>true</static><pose>-1.75 -1.75 1.05 0 {pitch} {yaw}</pose><link name="l">'
              f'<sensor name="camera" type="camera"><camera><horizontal_fov>1.02</horizontal_fov><image><width>{SIZE[0]}</width>'
              f'<height>{SIZE[1]}</height></image><clip><near>.05</near><far>30</far></clip></camera><always_on>1</always_on>'
              f'<update_rate>30</update_rate><topic>cell_camera</topic></sensor></link></model>')
    return world.replace("</world>", extra + "</world>")


PLUGINS = ('<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>'
           '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>')
plain_world, frames, arm, links = rg.world_sdf, [], looks.Arm(), {}


def receive(msg):
    frames.append(np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3))


def move_arm(ecm, t, y, z):
    """The arm is a picture that follows the fork. It is redrawn 30 times a second and touches nothing."""
    if round(t * 1000) % 33:
        return
    for name, _, T in arm.poses(y, z):
        if name not in links:
            links[name] = Model(World(world_entity(ecm)).model_by_name(ecm, name))
        w, x, y_, z_ = looks.quat(T)
        links[name].set_world_pose_cmd(ecm, Pose3d(Vector3d(*T[:3, 3]), Quaterniond(w, x, y_, z_)))


node = Node()
node.subscribe(Image, "cell_camera", receive)
move = Transfer(a.profile, d.STROKE, a.time)
result = score(rg.run(move, mu=a.mu, world=full_world, also=move_arm), move, a.mu)
print("%s, slide %.2f mm, predicted %.2f mm, frames %d"
      % (result["outcome"], result["slide_mm"], result["predicted_slide_mm"], len(frames)), flush=True)

out = "docs/gazebo.png" if a.still else f"docs/{result['outcome'].replace(' ', '_')}_{a.profile}_{a.time:g}s_mu{a.mu:g}.mp4"
if a.still:
    frames = [frames[int(len(frames) * .55)]]
save = ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "%dx%d" % SIZE, "-r", "30", "-i", "-"]
subprocess.run(save + ([] if a.still else ["-pix_fmt", "yuv420p"]) + [out], input=b"".join(f.tobytes() for f in frames), check=True)
os._exit(0)            # the render thread does not always stop by itself on a Mac
