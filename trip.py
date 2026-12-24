"""The whole trip: the robot leaves the storage rack with four lot boxes, drives to the tool, and delivers two cassettes.

Everything stands on one moving base, so driving, braking and turning push the cassettes for real.

  python trip.py                  a good trip
  python trip.py --stop 4         emergency stop on the way, braking at 4 m/s^2
  python trip.py --turn 0.8       turntable does its quarter turn in 0.8 s instead of 3 s
  python trip.py --park 5 0 0     parks 5 mm too far from the tool, without noticing (x mm, y mm, degrees)
  python trip.py --accel 4.5      arm carries the cassettes too hard
  python trip.py --speed 2.2      drives much faster than a real one may

All of them run in Genesis. For the same trip in Gazebo:  pixi run python trip.py --gazebo
Add --square for Gazebo's standard engine, whose friction is up to 41% too strong along a diagonal.
"""
import argparse
import json
import os
import re
import subprocess
import tempfile
import time
import numpy as np
import design as d
import robot
from cell import arm, layout as L
from job import Job, LOADED_INERTIA, SHELF, report, score, table_parts, turned
from motion import Profile

SPEED = 0.8                          # top speed in m/s, as listed for a real 200 mm wafer fab robot
DOCK_SPEED = 0.3                     # sideways, up to the tool
HEAVY = 5000.0                       # kg. Far too heavy on purpose, so the wheels follow the plan almost exactly


class Drive:
    """From the rack up the aisle, turning on the way, then sideways up to the tool."""
    def __init__(self, stop=None, park=(0, 0, 0), speed=SPEED):
        x, y, turn = L.RACK
        self.begin, self.stop = np.array([x, y, np.radians(turn)]), stop
        self.aisle = np.array([x, L.ROBOT[1], 0])
        self.end = np.array([*L.ROBOT[:2], 0]) + [park[0] / 1000, park[1] / 1000, np.radians(park[2])]
        length = np.linalg.norm((self.aisle - self.begin)[:2])
        self.up = Profile("quintic", 1.0, 1.875 * length / speed)            # 1.875: peak over average speed of a quintic
        self.dock = Profile("quintic", 1.0, 1.875 * (x - L.ROBOT[0]) / DOCK_SPEED)
        self.starts = [0.5]
        if stop:                     # brake hard halfway, wait, then drive the rest
            self.brake = speed / stop
            done = 0.5 + speed * self.brake / 2 / length
            if done >= 1:
                raise ValueError(f"Braking at {stop:g} m/s^2 from {speed:g} m/s takes too long: the robot would pass the end of the aisle")
            self.rest = Profile("quintic", 1 - done, 1.875 * (1 - done) * length / speed)
            self.starts += [0.5 + self.up.time / 2, 0.5 + self.up.time / 2 + self.brake + 1.0]
            self.starts.append(self.starts[-1] + self.rest.time + 0.3)
            self.rate, self.done = speed / length, done
        else:
            self.starts.append(0.5 + self.up.time + 0.3)
        self.time = self.starts[-1] + self.dock.time + 0.3

    def base(self, t):
        """Planned x, y and turn of the robot at each time in t."""
        part = lambda move, start: move.position(np.clip(t - start, 0, move.time))
        way = part(self.up, self.starts[0])
        if self.stop:
            s = np.clip(t - self.starts[1], 0, self.brake)
            slow = 0.5 + self.rate * (s - s**2 / (2 * self.brake))
            way = np.where(t < self.starts[1], way, slow + part(self.rest, self.starts[2]))
        return (self.begin + way[:, None] * (self.aisle - self.begin)
                + part(self.dock, self.starts[-1])[:, None] * (self.end - self.aisle))


class Trip:
    def __init__(self, accel=1.5, other=0.8, turn=3.0, stop=None, park=(0, 0, 0), speed=SPEED):
        self.drive = Drive(stop, park, speed)
        self.job = Job(accel, other, turn, begin=self.drive.time, stowed=True)
        self.t = self.job.t


def mobile_urdf(base_mass):
    """Base, turntable with boxes, and arm as one machine. The base slides along x and y and turns."""
    def link(name, mass):
        return f'<link name="{name}"><inertial><mass value="{mass}"/><inertia ixx="{mass}" iyy="{mass}" izz="{mass}" ixy="0" ixz="0" iyz="0"/></inertial></link>'

    def joint(name, kind, parent, child, axis="0 0 1", z=0.0):
        return (f'<joint name="{name}" type="{kind}"><parent link="{parent}"/><child link="{child}"/><origin xyz="0 0 {z}"/>'
                f'<axis xyz="{axis}"/><limit lower="-10" upper="10" effort="1e7" velocity="100"/></joint>')
    return ('<robot name="mobile"><link name="floor"/>' + link("a", 1.0) + link("b", 1.0) + link("chassis", base_mass) + '<link name="post"/>'
            + joint("base_x", "prismatic", "floor", "a", "1 0 0") + joint("base_y", "prismatic", "a", "b", "0 1 0")
            + joint("base_turn", "revolute", "b", "chassis") + joint("hub", "fixed", "chassis", "post", z=L.TABLE_Z)
            + joint("bolts", "fixed", "chassis", "base", z=L.FLANGE_Z) + table_parts() + robot.parts() + "</robot>")


class Control:
    """Everything that is commanded, in both simulators. Order of the joints: base x, y, turn, table, then the arm's six."""
    JOINTS = ["base_x", "base_y", "base_turn", "turn", *[f"joint{i}" for i in range(1, 7)]]

    def __init__(self, trip, dt, base_mass=HEAVY):
        self.t = np.arange(round(trip.t / dt) + 2) * dt
        self.steps, self.every = range(1, len(self.t) - 1), round(0.002 / dt)
        self.arm = robot.Motors()
        self.arm.follow(trip.job.fork(self.t), dt)
        self.plan = np.c_[trip.drive.base(self.t), trip.job.table(self.t)]
        self.speed = np.gradient(self.plan, dt, axis=0)
        self.pull = np.gradient(self.speed, dt, axis=0)
        self.pull[:, 3] += self.pull[:, 2]               # the table also has to follow the turning base
        self.size = np.array([base_mass, base_mass, base_mass, LOADED_INERTIA])
        self.lid, self.last, self.stop, self.log = trip.job.open(self.t), None, None, []
        self.start = np.r_[self.plan[0], self.arm.plan[0]]

    def cassettes(self):
        """Position and turn about z of each cassette at the start, in its box."""
        x, y, turn = self.plan[0, :3]
        for a in turn - np.arange(4) * np.pi / 2:
            yield np.array([x, y, 0]) + turned(a) @ [-L.BOX_OUT, -L.BOX_SIDE, SHELF], a

    def forces(self, k, now, going):
        """Force or torque of every joint for step k, from where the joints are and how fast they move."""
        go = k if self.last is None else self.last
        push = self.arm.push(go, now[4:], going[4:])
        if self.arm.over and self.last is None:          # over a limit: a real arm stops here. This one's motors freeze,
            self.last = go = k                           # and its springy joints swing on for a few mm
            self.stop = dict(seconds=self.t[k], **self.arm.worst())
            self.arm.speed[k] = 0
        want, rate, pull = self.plan[k].copy(), self.speed[k].copy(), self.pull[k].copy()
        if go != k:                                      # the table waits too
            want[3], rate[3], pull[3] = self.plan[go, 3], 0, 0
        return np.r_[self.size * (pull + 60**2 * (want - now[:4]) + 2 * 60 * (rate - going[:4])), push]

    def note(self, k, now, cassettes, *more):
        """Add one row to the log: the columns of job.py, then the robot's x, y and turn, and how far the lid is open."""
        fork = robot.fork_pose(now[4:], arm.pose((*now[:2], L.ROBOT[2]), (0, 0, now[2])))
        self.log.append([self.t[k], *fork[:3, 3], *fork[:3, :3].ravel(), *now[4:], now[3], *np.ravel(cassettes),
                         *self.arm.torque, self.arm.over, *now[:3], self.lid[k if self.last is None else self.last], *more])


def in_genesis(control, mu, dt, base_mass):
    """Logs three more columns: the contact force on the fork (x, y, z)."""
    import genesis as gs
    from run_arm import where
    from run_genesis import start, add_stands, add_cassette
    scene, grip = start(mu, dt)
    add_stands(scene, grip)
    file = f"{tempfile.mkdtemp()}/mobile.urdf"
    open(file, "w").write(mobile_urdf(base_mass))
    body = scene.add_entity(gs.morphs.URDF(file=file, pos=(0, 0, L.FLOOR), fixed=True), material=grip())
    cassettes = [add_cassette(scene, grip) for _ in range(4)]
    scene.build()
    joints = [body.get_joint(n).dofs_idx_local[0] for n in control.JOINTS]
    body.set_dofs_armature(np.zeros(10), joints)
    body.set_dofs_position(control.start, joints)
    for c, (place, a) in zip(cassettes, control.cassettes()):
        c.set_pos(place)
        c.set_quat(np.array([np.cos(a / 2), 0, 0, np.sin(a / 2)]))
    touch = lambda: body.get_links_net_contact_force()[body.get_joint("joint6").link.idx_local].cpu().numpy()
    state = lambda: [f(joints).cpu().numpy() for f in (body.get_dofs_position, body.get_dofs_velocity)]
    for k in control.steps:
        body.control_dofs_force(control.forces(k, *state()), joints)
        if control.last == k:
            control.stop["fork_force"] = np.linalg.norm(touch())
        scene.step()
        if k % control.every == 0:
            control.note(k, state()[0], [where(c) for c in cassettes], *touch())


# Bullet only lets a machine slide if its first part is bolted to the world, and that part needs a mass.
FIXED = '<link name="floor"><inertial><mass value="1.0"/><inertia ixx="1.0" iyy="1.0" izz="1.0" ixy="0" ixz="0" iyz="0"/></inertial></link>'


def in_gazebo(control, mu, dt, base_mass, square=False):
    """The same machine, turned into Gazebo's own file format."""
    from gz.sim import TestFixture, World, Model, Link, Joint, world_entity
    from run_gazebo import BULLET, cassette, empty_world, stands
    folder, part = tempfile.mkdtemp(), {}
    machine = mobile_urdf(base_mass).replace('<link name="floor"/>', FIXED)
    open(f"{folder}/mobile.urdf", "w").write(machine)
    body = subprocess.run(["gz", "sdf", "-p", f"{folder}/mobile.urdf"], check=True, capture_output=True, text=True).stdout
    body = body[body.index("<model"):body.index("</sdf>")]
    body = body.replace(">", f"><pose>0 0 {L.FLOOR} 0 0 0</pose><self_collide>true</self_collide>", 1)      # the fork can hit the boxes
    body = body.replace("</model>", "<joint name='held' type='fixed'><parent>world</parent><child>floor</child></joint></model>")

    # Friction 1 for Bullet: see cassette(). The direction is for the standard engine, which limits friction in two directions
    # separately. On the fork they must line up with the rails.
    def grip(shape):
        name, inside = shape.groups()
        way = "0 1 0" if "arm_" in name else "0 0 0"
        return (f"<collision name='{name}'>{inside}<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2><fdir1>{way}</fdir1></ode>"
                "<bullet><friction>1</friction><friction2>1</friction2></bullet></friction></surface></collision>")
    body = re.sub("<collision name='(.*?)'>(.*?)</collision>", grip, body, flags=re.S)
    boxes = "".join(cassette(mu, f"cassette{n}", f"{x} {y} {z} 0 0 {a}") for n, ((x, y, z), a) in enumerate(control.cassettes()))
    world = empty_world(dt) if square else empty_world(dt, engine=BULLET)
    open(f"{folder}/trip.sdf", "w").write(world + stands(mu) + boxes + body + "</world></sdf>")
    state = [control.start, np.zeros(10)]

    def pre(info, ecm):
        if not part:
            world = World(world_entity(ecm))
            machine = Model(world.model_by_name(ecm, "mobile"))
            part["joints"] = [Joint(machine.joint_by_name(ecm, n)) for n in control.JOINTS]
            part["cassettes"] = [Link(Model(world.model_by_name(ecm, f"cassette{n}")).link_by_name(ecm, "l")) for n in range(4)]
            for joint, start in zip(part["joints"], control.start):
                joint.enable_position_check(ecm, True)
                joint.enable_velocity_check(ecm, True)
                joint.reset_position(ecm, [start])
        for joint, force in zip(part["joints"], control.forces(info.iterations, *state)):
            joint.set_force(ecm, [force])

    def post(info, ecm):
        state[:] = [np.array([f(ecm)[0] for f in fs]) for fs in ([j.position for j in part["joints"]], [j.velocity for j in part["joints"]])]
        if info.iterations % control.every == 0:
            poses = [c.world_pose(ecm) for c in part["cassettes"]]
            control.note(info.iterations, state[0], [[p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z()]
                                                     for p, q in ((c.pos(), c.rot()) for c in poses)])

    fixture = TestFixture(f"{folder}/trip.sdf")
    fixture.on_pre_update(pre)
    fixture.on_post_update(post)
    fixture.finalize()
    fixture.server().run(True, len(control.steps), False)


def run(trip, mu=d.FRICTION, dt=0.0005, base_mass=HEAVY, gazebo=False, square=False):
    """The log, and what stopped the arm, if anything did."""
    control = Control(trip, dt, base_mass)
    if gazebo:
        in_gazebo(control, mu, dt, base_mass, square)
    else:
        in_genesis(control, mu, dt, base_mass)
    return np.array(control.log), control.stop


def file_name(accel=1.5, other=0.8, turn=3.0, stop=None, park=(0, 0, 0), speed=SPEED, mu=d.FRICTION, dt=0.0005, base=HEAVY,
              gazebo=False, square=False):
    """Where a trip is saved, without the ending. Every option has to show up in it, or one run could overwrite another."""
    name = f"runs/trip_accel{accel:g}_turn{turn:g}_stop{stop or 0:g}_park{'_'.join(f'{v:g}' for v in park)}_mu{mu:g}_dt{dt:g}"
    return (name + f"_other{other:g}" * (other != 0.8) + f"_base{base:g}" * (base != HEAVY) + f"_speed{speed:g}" * (speed != SPEED)
            + "_gazebo" * gazebo + "_square" * square)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--accel", type=float, default=1.5, help="peak acceleration while carrying, m/s^2")
    p.add_argument("--other", type=float, default=0.8, help="peak acceleration of the arm's other moves, m/s^2")
    p.add_argument("--turn", type=float, default=3.0, help="seconds for a quarter turn of the table")
    p.add_argument("--stop", type=float, help="emergency stop on the way, braking at this many m/s^2")
    p.add_argument("--park", type=float, nargs=3, default=(0, 0, 0), help="parking error: x mm, y mm, degrees")
    p.add_argument("--speed", type=float, default=SPEED, help="top speed up the aisle, m/s")
    p.add_argument("--gazebo", action="store_true", help="simulate in Gazebo instead of Genesis")
    p.add_argument("--square", action="store_true", help="with --gazebo: use its standard engine, with friction limits like a square")
    p.add_argument("--mu", type=float, default=d.FRICTION)
    p.add_argument("--dt", type=float, default=0.0005)
    p.add_argument("--base", type=float, default=HEAVY, help="mass of the robot base, kg")
    a = p.parse_args()
    if min(a.accel, a.other, a.turn, a.speed, a.base, a.dt) <= 0 or (a.stop or 0) < 0 or a.mu < 0:
        p.error("accelerations, times, speeds, masses and friction cannot be negative, and only --stop and --mu can be 0")
    if abs(round(0.002 / a.dt) * a.dt - 0.002) > 1e-9:
        p.error("--dt must fit a whole number of times into 0.002 s, because the log keeps one row every 2 ms")
    if a.square and not a.gazebo:
        p.error("--square is an engine of Gazebo, so it needs --gazebo")
    clock, trip = time.time(), Trip(a.accel, a.other, a.turn, a.stop, a.park, a.speed)
    log, stop = run(trip, a.mu, a.dt, a.base, a.gazebo, a.square)
    result = score(log, trip.job)
    os.makedirs("runs", exist_ok=True)
    name = file_name(**vars(a))
    np.save(name + ".npy", log)
    json.dump(dict(options=vars(a), seconds=trip.t, stop=stop, **result), open(name + ".json", "w"), indent=1, default=float)
    print(f"{name}: {result['outcome']}, {trip.t:.1f} s (took {time.time() - clock:.0f} s to simulate)")
    if stop:
        print("  the arm stopped at {seconds:.2f} s: joint {joint} {what} {value:.0f} {unit}, limit {limit:.0f}".format(**stop)
              + (f", force on the fork {stop['fork_force']:.0f} N" if "fork_force" in stop else ""))
    report(result)
