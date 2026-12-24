"""Does friction hold equally well in every direction? It should, but a simulator may simplify it.

  python check_friction.py genesis
  python check_friction.py gazebo      its Bullet engine, used for the whole trip
  python check_friction.py square      its standard engine, used for the single transfers

A cassette on a flat floor is pushed with 3.4 m/s^2 for 0.2 s. Friction of 0.3 can hold 2.9, so by hand
calculation it slides 9.1 mm, whichever way it is pushed."""
import os
import sys
import tempfile
import numpy as np
import design as d

PUSH, START, END, DT = 3.4, 0.1, 0.3, 0.0005
FLOOR = ("floor", (0, 0, -.05), (2, 2, .1))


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
    fixture.server().run(True, round(END / DT), False)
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
    for k in range(1, round(END / DT) + 1):
        if k * DT > START:
            scene.rigid_solver.apply_links_external_wrench(np.array([force]), links_idx=[cassette.base_link_idx])
        scene.step()
        places.append(cassette.get_pos().cpu().numpy()[:2])
    return np.array(places)


if __name__ == "__main__":
    for degrees in (0, 22.5, 45, 90):
        way = np.radians(degrees)
        path = globals()[sys.argv[1]](d.MASS * PUSH * np.array([np.cos(way), np.sin(way), 0]))
        slid = np.linalg.norm(path[-1] - path[round(START / DT) - 1]) * 1000
        print(f"pushed at {degrees:4.1f} degrees: slid {slid:5.2f} mm, by hand {(PUSH - d.FRICTION * d.G) * (END - START)**2 / 2 * 1000:.2f} mm", flush=True)
    os._exit(0)
