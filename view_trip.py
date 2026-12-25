"""One shot of a recorded trip, drawn by the simulator that made the recording. Nothing is simulated again.
  python view_trip.py runs/trip_X.npy OUT.mp4 VIEW START END SPEED                      a Genesis recording
  pixi run python view_trip.py runs/trip_X_gazebo.npy OUT.mp4 VIEW START END SPEED      a Gazebo recording
Views are listed in cell/looks.py. both.py --quick puts both side by side."""
import os
import subprocess
import sys
import tempfile
import time
import numpy as np
from cell import looks

SIZE, FPS = (960, 720), 24


def eye(view, row):
    """Where the camera is and what it looks at."""
    at, to, _, _, rides = looks.VIEWS[view]
    T = looks.robot_pose(looks.base_of(row)) if rides else np.eye(4)
    return [(T @ [*p, 1])[:3] for p in (at, to)]


def shown(view, row):
    return [part for part in looks.snapshot(row) if not part[0].startswith(looks.VIEWS[view][3] or ("-",))]


def by_genesis(rows, view):
    import genesis as gs
    gs.init(backend=gs.cpu, precision="64", logging_level="error")
    scene = gs.Scene(show_viewer=False, vis_options=gs.options.VisOptions(
        ambient_light=(.42, .42, .44), shadow=False, background_color=(.8, .83, .86),
        lights=[dict(type="directional", dir=v, color=(1, 1, 1), intensity=i)
                for v, i in [((.3, .5, -1), 3.0), ((.9, .3, -.3), 1.8), ((-.3, .9, -.4), 1.4)]]))
    things = [scene.add_entity(gs.morphs.Mesh(file=file, fixed=True, collision=False, file_meshes_are_zup=True))
              for _, file, _ in shown(view, rows[0])]
    wide = 18 / looks.VIEWS[view][2]
    camera = scene.add_camera(res=SIZE, fov=2 * np.degrees(np.arctan(wide * SIZE[1] / SIZE[0])))
    scene.build()
    for row in rows:
        for thing, (_, _, T) in zip(things, shown(view, row)):
            thing.set_pos(T[:3, 3]), thing.set_quat(looks.quat(T))
        at, to = eye(view, row)
        camera.set_pose(pos=at, lookat=to, up=(0, 0, 1))
        scene.visualizer.update_visual_states()
        yield np.asarray(camera.render(force_render=True)[0], dtype=np.uint8)[..., :3]


def by_gazebo(rows, view):
    """Every part is a weightless body without contact shapes. It is put in place before each picture."""
    from gz.math import Pose3d, Quaterniond, Vector3d
    from gz.msgs.image_pb2 import Image
    from gz.sim import Model, TestFixture, World, world_entity
    from gz.transport import Node
    from run_gazebo import empty_world

    def pose(T):
        return Pose3d(Vector3d(*T[:3, 3]), Quaterniond(*looks.quat(T)))

    def aim(row):
        """A Gazebo camera looks along its x axis."""
        at, to = eye(view, row)
        x = (to - at) / np.linalg.norm(to - at)
        y = np.cross([0, 0, 1], x) / np.linalg.norm(np.cross([0, 0, 1], x))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = np.column_stack([x, y, np.cross(x, y)]), at
        return T

    world = empty_world(1 / FPS, '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>')
    body = '<model name="{}"><link name="l"><gravity>false</gravity>{}</link></model>'
    for name, file, _ in shown(view, rows[0]):
        world += body.format(name, f'<visual name="v"><geometry><mesh><uri>file://{file}</uri></mesh></geometry></visual>')
    world += body.format("camera", f'<sensor name="camera" type="camera"><camera><horizontal_fov>{2 * np.arctan(18 / looks.VIEWS[view][2])}'
                         f'</horizontal_fov><image><width>{SIZE[0]}</width><height>{SIZE[1]}</height></image><clip><near>.05</near><far>30</far></clip>'
                         f'</camera><always_on>1</always_on><update_rate>{FPS}</update_rate><topic>trip_camera</topic></sensor>')
    lamp = lambda n, p, e: (f'<light type="point" name="{n}"><pose>{p} 0 0 0</pose><diffuse>{e} {e} {e} 1</diffuse><specular>.2 .2 .2 1</specular>'
                            '<attenuation><range>12</range><constant>.6</constant><linear>.12</linear><quadratic>.03</quadratic></attenuation></light>')
    world += lamp("a", "-1.6 -1.6 1.6", .7) + lamp("b", ".4 -.6 1.7", .5) + lamp("c", "1.6 -1.8 1.6", .5) + lamp("d", "1.8 1.2 1.4", .4) + lamp("e", "5.0 -2.2 1.6", .6)
    world += "<scene><ambient>.55 .55 .57 1</ambient><background>.8 .83 .86 1</background></scene></world></sdf>"
    path, models, pictures = tempfile.mkdtemp() + "/view.sdf", {}, {}
    open(path, "w").write(world)

    def place(info, ecm):
        row = rows[max(info.iterations - 2, 0)]          # Gazebo skips the picture of the very first step
        for name, _, T in shown(view, row) + [("camera", None, aim(row))]:
            if name not in models:
                models[name] = Model(World(world_entity(ecm)).model_by_name(ecm, name))
            models[name].set_world_pose_cmd(ecm, pose(T))

    def receive(msg):
        second = msg.header.stamp.sec + msg.header.stamp.nsec / 1e9
        pictures[round(second * FPS) - 2] = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)

    node = Node()
    node.subscribe(Image, "trip_camera", receive)
    fixture = TestFixture(path)
    fixture.on_pre_update(place)
    fixture.finalize()
    fixture.server().run(True, len(rows) + 1, False)
    for _ in range(50):                                  # the last pictures arrive a moment later
        time.sleep(0 if len(rows) - 1 in pictures else .1)
    for k in range(len(rows)):
        yield pictures[k]


if __name__ == "__main__":
    file, out, view = sys.argv[1:4]
    start, end, speed = map(float, sys.argv[4:7])
    log = np.load(file)
    rows = log[np.minimum(np.searchsorted(log[:, 0], np.arange(start, end, speed / FPS)), len(log) - 1)]
    video = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "%dx%d" % SIZE,
                              "-r", str(FPS), "-i", "-", "-crf", "10", "-pix_fmt", "yuv420p", out], stdin=subprocess.PIPE)
    for picture in (by_gazebo if "_gazebo" in file else by_genesis)(rows, view):
        video.stdin.write(picture.tobytes())
    video.stdin.close()
    failed = video.wait()
    sys.stdout.flush()
    os._exit(failed)            # Gazebo's render thread does not always stop by itself on a Mac
