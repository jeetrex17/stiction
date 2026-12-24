"""Run one transfer in Gazebo. The fork follows the plan; the cassette is a free body."""
import os
import tempfile
import numpy as np
from gz.math import Vector3d
from gz.sim import TestFixture, World, Model, Link, Joint, world_entity
import design as d
from motion import Transfer


def shapes(boxes, mu, colour, bullet=1):
    """bullet: friction for the Bullet engine only. It multiplies the values of the two parts that touch."""
    out = ""
    for name, c, s in boxes:
        geom = f"<geometry><box><size>{s[0]} {s[1]} {s[2]}</size></box></geometry>"
        pose = f"<pose>{c[0]} {c[1]} {c[2]} 0 0 0</pose>"
        out += (f'<collision name="{name}">{pose}{geom}<surface><friction><ode><mu>{mu}</mu>'
                f'<mu2>{mu}</mu2></ode><bullet><friction>{bullet}</friction><friction2>{bullet}</friction2></bullet></friction></surface></collision>'
                f'<visual name="{name}">{pose}{geom}<material><ambient>{colour}</ambient>'
                f'<diffuse>{colour}</diffuse></material></visual>')
    return out


def inertial(mass, z, i):
    return (f"<inertial><pose>0 0 {z} 0 0 0</pose><mass>{mass}</mass><inertia><ixx>{i[0]}</ixx>"
            f"<iyy>{i[1]}</iyy><izz>{i[2]}</izz></inertia></inertial>")


def empty_world(dt, extra="", engine="gz-physics-dartsim-plugin"):
    """The start of a world file. End it with </world></sdf>."""
    return f"""<?xml version="1.0"?><sdf version="1.9"><world name="cell"><gravity>0 0 -{d.G}</gravity>
<physics name="p" type="dart"><max_step_size>{dt}</max_step_size><real_time_factor>0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"><engine><filename>{engine}</filename></engine></plugin>{extra}"""


BULLET = "gz-physics-bullet-featherstone-plugin"      # its friction is round: equally strong in every direction


def stands(mu):
    return f'<model name="stands"><static>true</static><link name="l">{shapes(d.stand_boxes() + d.ground_boxes(), mu, ".6 .6 .6 1")}</link></model>'


def cassette(mu, name="cassette", place=""):
    """No joint connects it to anything. place: x y z roll pitch yaw.
    Bullet also counts each value twice, so the cassette gets the square root of mu, and everything it touches gets 1.
    Up and down along a wall it counts only once, so there friction is too strong: 0.55 instead of 0.3."""
    return (f'<model name="{name}">{f"<pose>{place}</pose>" if place else ""}<link name="l">{inertial(d.MASS, d.COM_Z, d.box_inertia(d.MASS, d.BODY))}'
            f'{shapes(d.cassette_boxes(), mu, ".45 .6 .75 1", mu ** 0.5)}</link></model>')


def world_sdf(mu, dt, extra=""):
    """Stands, one cassette, and a fork that moves on two sliding joints."""
    slide = lambda name, parent, child, axis: (
        f'<joint name="{name}" type="prismatic"><parent>{parent}</parent><child>{child}</child>'
        f'<axis><xyz>{axis}</xyz><limit><lower>-5</lower><upper>5</upper><effort>1e6</effort></limit></axis></joint>')
    heavy = inertial(d.FORK_MASS, 0.17, (1, 1, 1))
    return f"""{empty_world(dt, extra)}{stands(mu)}{cassette(mu)}
<model name="fork"><pose>0 {-Transfer.OUT} {Transfer.CLEAR} 0 0 0</pose>
<link name="carriage">{heavy}</link><link name="fork">{heavy}{shapes(d.fork_boxes(), mu, ".9 .55 .2 1")}</link>
{slide("along", "world", "carriage", "0 1 0")}{slide("up", "carriage", "fork", "0 0 1")}</model>
</world></sdf>"""


def run(transfer, mu=d.FRICTION, dt=0.001, world=world_sdf, also=None):
    """world and also are for view_gazebo.py: a world with more pictures in it, and a function called every step."""
    path = os.path.join(tempfile.mkdtemp(), "cell.sdf")
    open(path, "w").write(world(mu, dt))
    part, log = {}, []

    def pre(info, ecm):
        if not part:
            w = World(world_entity(ecm))
            fork = Model(w.model_by_name(ecm, "fork"))
            part["y"] = Joint(fork.joint_by_name(ecm, "along"))
            part["z"] = Joint(fork.joint_by_name(ecm, "up"))
            part["fork"] = Link(fork.link_by_name(ecm, "fork"))
            part["cassette"] = Link(Model(w.model_by_name(ecm, "cassette")).link_by_name(ecm, "l"))
        # Speed that takes the fork from where it is now to where it should be next
        t = info.sim_time.total_seconds()
        now = log[-1][1:3] if log else (-Transfer.OUT, Transfer.CLEAR)
        target = transfer.fork(t)
        part["y"].set_velocity(ecm, [(target[0] - now[0]) / dt])
        part["z"].set_velocity(ecm, [(target[1] - now[1]) / dt])
        if also:
            also(ecm, t, *now)

    def post(info, ecm):
        f, c = part["fork"].world_pose(ecm), part["cassette"].world_pose(ecm)
        if f is None or c is None:
            return
        p, q = c.pos(), c.rot()
        log.append([info.sim_time.total_seconds(), f.pos().y(), f.pos().z(),
                    p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z()])

    fixture = TestFixture(path)
    fixture.on_pre_update(pre)
    fixture.on_post_update(post)
    fixture.finalize()
    fixture.server().run(True, round(transfer.duration / dt), False)
    return np.array(log)
