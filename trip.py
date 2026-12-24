"""The whole trip: the robot leaves the storage rack with four lot boxes, drives to the tool, and delivers two cassettes.

Everything stands on one moving base, so driving, braking and turning push the cassettes for real.

  python trip.py                  a good trip
  python trip.py --stop 4         emergency stop on the way, braking at 4 m/s^2
  python trip.py --turn 0.8       turntable does its quarter turn in 0.8 s instead of 3 s
  python trip.py --park 5 0 0     parks 5 mm too far from the tool, without noticing (x mm, y mm, degrees)
  python trip.py --accel 4.5      arm carries the cassettes too hard
"""
import argparse
import json
import os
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
    def __init__(self, stop=None, park=(0, 0, 0)):
        x, y, turn = L.RACK
        self.begin, self.stop = np.array([x, y, np.radians(turn)]), stop
        self.aisle = np.array([x, L.ROBOT[1], 0])
        self.end = np.array([*L.ROBOT[:2], 0]) + [park[0] / 1000, park[1] / 1000, np.radians(park[2])]
        length = np.linalg.norm((self.aisle - self.begin)[:2])
        self.up = Profile("quintic", 1.0, 1.875 * length / SPEED)            # 1.875: peak over average speed of a quintic
        self.dock = Profile("quintic", 1.0, 1.875 * (x - L.ROBOT[0]) / DOCK_SPEED)
        self.starts = [0.5]
        if stop:                     # brake hard halfway, wait, then drive the rest
            self.brake = SPEED / stop
            done = 0.5 + SPEED * self.brake / 2 / length
            self.rest = Profile("quintic", 1 - done, 1.875 * (1 - done) * length / SPEED)
            self.starts += [0.5 + self.up.time / 2, 0.5 + self.up.time / 2 + self.brake + 1.0]
            self.starts.append(self.starts[-1] + self.rest.time + 0.3)
            self.rate, self.done = SPEED / length, done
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
    def __init__(self, accel=1.5, other=0.8, turn=3.0, stop=None, park=(0, 0, 0)):
        self.drive = Drive(stop, park)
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


def run(trip, mu=d.FRICTION, dt=0.0005, base_mass=HEAVY):
    """The log, and what stopped the arm, if anything did. One row every 2 ms: the columns of job.py, then the robot's
    x, y and turn, how far the lid is open, and the contact force on the fork (x, y, z)."""
    import genesis as gs
    from run_arm import Arm, fork_pose, where
    from run_genesis import start, add_stands, add_cassette
    scene, grip = start(mu, dt)
    add_stands(scene, grip)
    file = f"{tempfile.mkdtemp()}/mobile.urdf"
    open(file, "w").write(mobile_urdf(base_mass))
    body = scene.add_entity(gs.morphs.URDF(file=file, pos=(0, 0, L.FLOOR), fixed=True), material=grip())
    cassettes = [add_cassette(scene, grip) for _ in range(4)]
    scene.build()

    dof = lambda *names: [body.get_joint(n).dofs_idx_local[0] for n in names]
    wheels, disc = dof("base_x", "base_y", "base_turn"), dof("turn")
    ur = Arm.__new__(Arm)                                # the same arm, on a body that is already there
    ur.body, ur.dofs = body, dof(*[f"joint{i}" for i in range(1, 7)])
    t = np.arange(round(trip.t / dt) + 2) * dt
    ur.ready(trip.job.fork(t), dt)
    body.set_dofs_armature(np.zeros(4), wheels + disc)

    plan = np.c_[trip.drive.base(t), trip.job.table(t)]  # base x, y, turn and table angle
    speed = np.gradient(plan, dt, axis=0)
    push = np.gradient(speed, dt, axis=0)
    push[:, 3] += push[:, 2]                             # the table also has to follow the turning base
    body.set_dofs_position(plan[0], wheels + disc)
    size = np.array([base_mass, base_mass, base_mass, LOADED_INERTIA])
    x, y, turn = plan[0, :3]
    for k, c in enumerate(cassettes):
        a = turn - k * np.pi / 2
        c.set_pos(np.array([x, y, 0]) + turned(a) @ [-L.BOX_OUT, -L.BOX_SIDE, SHELF])
        c.set_quat(np.array([np.cos(a / 2), 0, 0, np.sin(a / 2)]))
    touch = lambda: body.get_links_net_contact_force()[body.get_joint("joint6").link.idx_local].cpu().numpy()
    lid, log, last, stop = trip.job.open(t), [], None, None
    for k in range(1, len(t) - 1):
        if last is None:
            ur.step(k)
            if ur.over:                                  # over a limit: a real arm stops here. This one's motors freeze,
                last = k                                 # and its springy joints swing on for a few mm
                stop = dict(seconds=t[k], **ur.worst(), fork_force=touch().tolist())
        else:
            ur.speed[last] = 0
            ur.step(last)
        now, going = (f(wheels + disc).cpu().numpy() for f in (body.get_dofs_position, body.get_dofs_velocity))
        go = k if last is None else last                 # the table waits too
        want, rate, pull = plan[k].copy(), speed[k].copy(), push[k].copy()
        if go != k:
            want[3], rate[3], pull[3] = plan[go, 3], 0, 0
        body.control_dofs_force(size * (pull + 60**2 * (want - now) + 2 * 60 * (rate - going)), wheels + disc)
        scene.step()
        if k % round(0.002 / dt) == 0:
            q = ur.angles()
            here = body.get_dofs_position(wheels + disc).cpu().numpy()
            fork = fork_pose(q, arm.pose((*here[:2], L.ROBOT[2]), (0, 0, here[2])))
            log.append([t[k], *fork[:3, 3], *fork[:3, :3].ravel(), *q, here[3], *[v for c in cassettes for v in where(c)],
                        *ur.torque, ur.over, *here[:3], lid[go], *touch()])
    return np.array(log), stop


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--accel", type=float, default=1.5, help="peak acceleration while carrying, m/s^2")
    p.add_argument("--other", type=float, default=0.8, help="peak acceleration of the arm's other moves, m/s^2")
    p.add_argument("--turn", type=float, default=3.0, help="seconds for a quarter turn of the table")
    p.add_argument("--stop", type=float, help="emergency stop on the way, braking at this many m/s^2")
    p.add_argument("--park", type=float, nargs=3, default=(0, 0, 0), help="parking error: x mm, y mm, degrees")
    p.add_argument("--mu", type=float, default=d.FRICTION)
    p.add_argument("--dt", type=float, default=0.0005)
    p.add_argument("--base", type=float, default=HEAVY, help="mass of the robot base, kg")
    a = p.parse_args()
    clock, trip = time.time(), Trip(a.accel, a.other, a.turn, a.stop, a.park)
    log, stop = run(trip, a.mu, a.dt, a.base)
    result = score(log, trip.job)
    os.makedirs("runs", exist_ok=True)
    name = f"runs/trip_accel{a.accel:g}_turn{a.turn:g}_stop{a.stop or 0:g}_park{'_'.join(f'{v:g}' for v in a.park)}_mu{a.mu:g}_dt{a.dt:g}"
    name += f"_base{a.base:g}" * (a.base != HEAVY)
    np.save(name + ".npy", log)
    json.dump(dict(seconds=trip.t, stop=stop, **result), open(name + ".json", "w"), indent=1, default=float)
    print(f"{name}: {result['outcome']}, {trip.t:.1f} s (took {time.time() - clock:.0f} s to simulate)")
    if stop:
        print("  the arm stopped at {seconds:.2f} s: joint {joint} {what} {value:.0f} {unit}, limit {limit:.0f}".format(**stop)
              + f", force on the fork {np.linalg.norm(stop['fork_force']):.0f} N")
    report(result)
