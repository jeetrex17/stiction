"""Run one transfer in Genesis with the same shapes, masses, friction and planned motion."""
import tempfile
import numpy as np
import genesis as gs
import design as d
from motion import Transfer


def link(name, boxes, mass, z, i, colour):
    shapes = ""
    for _, c, s in boxes:
        body = (f'<origin xyz="{c[0]} {c[1]} {c[2]}"/><geometry><box size="{s[0]} {s[1]} {s[2]}"/></geometry>')
        shapes += f'<collision>{body}</collision><visual>{body}<material name="{name}"><color rgba="{colour}"/></material></visual>'
    return (f'<link name="{name}"><inertial><origin xyz="0 0 {z}"/><mass value="{mass}"/><inertia ixx="{i[0]}" '
            f'iyy="{i[1]}" izz="{i[2]}" ixy="0" ixz="0" iyz="0"/></inertial>{shapes}</link>')


def write_urdf():
    folder = tempfile.mkdtemp()
    slide = lambda name, parent, child, axis: (
        f'<joint name="{name}" type="prismatic"><parent link="{parent}"/><child link="{child}"/><axis xyz="{axis}"/>'
        f'<limit lower="-5" upper="5" effort="1e6" velocity="100"/></joint>')
    open(f"{folder}/cassette.urdf", "w").write('<robot name="cassette">' + link(
        "cassette", d.cassette_boxes(), d.MASS, d.COM_Z, d.box_inertia(d.MASS, d.BODY), ".45 .6 .75 1") + "</robot>")
    open(f"{folder}/fork.urdf", "w").write(
        '<robot name="fork"><link name="base"/>' + link("carriage", [], d.FORK_MASS, 0.17, (1, 1, 1), "1 1 1 1")
        + link("fork", d.fork_boxes(), d.FORK_MASS, 0.17, (1, 1, 1), ".9 .55 .2 1")
        + slide("along", "base", "carriage", "0 1 0") + slide("up", "carriage", "fork", "0 0 1") + "</robot>")
    return folder


def start(mu, dt, cone="elliptic", contact_time=None, many=False):
    """An empty scene, and the friction material that every part uses. many: let each copy of the scene differ."""
    if not gs._initialized:
        gs.init(backend=gs.cpu, precision="64", logging_level="error")
    scene = gs.Scene(
        sim_options=gs.options.SimOptions(dt=dt, gravity=(0, 0, -d.G)),
        rigid_options=gs.options.RigidOptions(friction_cone=getattr(gs.friction_cone, cone),
                                              constraint_timeconst=contact_time or 2 * dt,
                                              batch_links_info=many),
        show_viewer=False)
    return scene, lambda: gs.materials.Rigid(friction=mu)


def add_stands(scene, grip):
    for _, c, s in d.stand_boxes() + d.ground_boxes():
        scene.add_entity(gs.morphs.Box(pos=c, size=s, fixed=True), material=grip())


def add_cassette(scene, grip):
    return scene.add_entity(gs.morphs.URDF(file=f"{write_urdf()}/cassette.urdf"), material=grip())


def run(transfer, mu=d.FRICTION, dt=0.001, cone="elliptic", contact_time=None):
    """contact_time is how quickly contacts push back. Default: the stiffest Genesis allows, 2 * dt."""
    scene, grip = start(mu, dt, cone, contact_time)
    add_stands(scene, grip)
    cassette = add_cassette(scene, grip)
    fork = scene.add_entity(gs.morphs.URDF(file=f"{write_urdf()}/fork.urdf", fixed=True), material=grip())
    scene.build()

    # Drive the fork like a motor: a force from the planned acceleration, plus a correction for
    # position and speed errors. Overwriting its speed instead hides the acceleration from the
    # contact solver, and the cassette then creeps even when it should stick.
    moved = np.array([2 * d.FORK_MASS + d.MASS, d.FORK_MASS])    # mass moved by each joint (y, z)
    stiff, damp = moved * 200**2, moved * 2 * 200      # critically damped, 200 rad/s
    plan = np.array([transfer.fork(k * dt) for k in range(-1, round(transfer.duration / dt) + 2)])
    fork.set_dofs_position(plan[0])
    log = []
    for k in range(1, len(plan) - 1):
        want, speed = plan[k], (plan[k + 1] - plan[k - 1]) / (2 * dt)
        accel = (plan[k + 1] - 2 * plan[k] + plan[k - 1]) / dt**2
        here, going = fork.get_dofs_position().cpu().numpy(), fork.get_dofs_velocity().cpu().numpy()
        force = moved * accel + stiff * (want - here) + damp * (speed - going) + [0, d.FORK_MASS * d.G]
        fork.control_dofs_force(force)
        scene.step()
        here = fork.get_dofs_position().cpu().numpy()
        log.append([k * dt, *here, *cassette.get_pos().cpu().numpy(), *cassette.get_quat().cpu().numpy()])
    return np.array(log)[:round(transfer.duration / dt)]
