"""Does friction hold equally well in every direction? It should, but a simulator may simplify it.

  python check_friction.py genesis
  python check_friction.py gazebo      its Bullet engine, used for the whole trip
  python check_friction.py square      its standard engine, DART, used for the single transfers

A cassette on a flat floor is pushed for 0.2 s with 7.6 N, enough to speed it up by 3.4 m/s^2 if there were no
friction. Friction of 0.3 can hold 2.9, so by hand calculation it slides 9.14 mm in that time, whichever way it is
pushed. Then it coasts another 1.42 mm, so it stops after 10.56 mm.
The motion is saved in runs/push_*.npy for push_film.py."""
import os
import sys
import tempfile
import numpy as np
import design as d

PUSH, START, END, STOP, DT = 3.4, 0.1, 0.3, 0.4, 0.0005     # pushed from START to END, then left alone until STOP
FLOOR = ("floor", (0, 0, -.05), (2, 2, .1))


def at(path, t):
    """Where the cassette was at time t. The first row of the path is one step after the start."""
    return path[np.clip(round(t / DT) - 1, 0, len(path) - 1)]


def gazebo(force, square=False):
    from gz.math import Vector3d
    from gz.sim import Link, Model, TestFixture, World, world_entity
    from run_gazebo import BULLET, cassette, empty_world, shapes
    path, link, places = tempfile.mkdtemp() + "/push.sdf", [], []
    floor = f'<model name="floor"><static>true</static><link name="l">{shapes([FLOOR], d.FRICTION, "1 1 1 1")}</link></model>'
    world = empty_world(DT) if square else empty_world(DT, engine=BULLET)
    open(path, "w").write(world + floor + cassette(d.FRICTION) + "</world></sdf>")

    def pre(info, ecm):
        if not link:
            link.append(Link(Model(World(world_entity(ecm)).model_by_name(ecm, "cassette")).link_by_name(ecm, "l")))
        if START < info.sim_time.total_seconds() <= END:
            link[0].add_world_force(ecm, Vector3d(*force), Vector3d(0, 0, 0))

    def post(info, ecm):
        p = link[0].world_pose(ecm).pos()
        places.append([p.x(), p.y()])

    fixture = TestFixture(path)
    fixture.on_pre_update(pre)
    fixture.on_post_update(post)
    fixture.finalize()
    fixture.server().run(True, round(STOP / DT), False)
    return np.array(places)


def square(force):
    return gazebo(force, square=True)


def genesis(force):
    import genesis as gs
    from run_genesis import add_cassette, start
    scene, grip = start(d.FRICTION, DT)
    scene.add_entity(gs.morphs.Box(pos=FLOOR[1], size=FLOOR[2], fixed=True), material=grip())
    cassette, places = add_cassette(scene, grip), []
    scene.build()
    for k in range(1, round(STOP / DT) + 1):
        if START < k * DT <= END:
            scene.rigid_solver.apply_links_external_wrench(np.array([force]), links_idx=[cassette.base_link_idx],
                                                               ref=gs.link_ref_frame.link_COM)      # push at the centre of mass
        scene.step()
        places.append(cassette.get_pos().cpu().numpy()[:2])
    return np.array(places)


ENGINES = {"genesis": genesis, "gazebo": gazebo, "square": square}

if __name__ == "__main__":
    os.makedirs("runs", exist_ok=True)
    for degrees in (0, 22.5, 45, 90):
        way = np.radians(degrees)
        path = ENGINES[sys.argv[1]](d.MASS * PUSH * np.array([np.cos(way), np.sin(way), 0]))
        np.save(f"runs/push_{sys.argv[1]}_{degrees:g}.npy", path)
        slid = np.linalg.norm(at(path, END) - at(path, START)) * 1000
        print(f"pushed at {degrees:4.1f} degrees: slid {slid:5.2f} mm, by hand {(PUSH - d.FRICTION * d.G) * (END - START)**2 / 2 * 1000:.2f} mm", flush=True)
    sys.stdout.flush()
    os._exit(0)            # Gazebo does not always stop by itself on a Mac
