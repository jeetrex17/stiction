"""Run transfers in Genesis with the real arm carrying the fork, instead of a perfect path.
One transfer, or many side by side that differ in friction, weight and starting position."""
import tempfile
import numpy as np
import genesis as gs
import design as d
import robot
from robot import fork_pose
from run_genesis import start, add_stands, add_cassette

COLUMNS = ("fork_x " + " ".join(f"r{i}{j}" for i in "xyz" for j in "xyz") + " "        # extra columns: fork sideways,
           + " ".join(f"q{i}" for i in range(1, 7)) + " "                              # its rotation, joint angles,
           + " ".join(f"torque{i}" for i in range(1, 7)) + " over").split()            # torques asked for, limit exceeded yet?


class Arm(robot.Motors):
    """The arm in the simulator. Make it, build the scene, call ready(), then step(k) once per time step."""
    def __init__(self, scene, grip):
        file = f"{tempfile.mkdtemp()}/arm.urdf"
        open(file, "w").write(robot.urdf())
        self.body = scene.add_entity(gs.morphs.URDF(file=file, pos=robot.BASE[:3, 3], fixed=True), material=grip())

    def ready(self, fork_path, dt, shake_hz=d.SHAKE_HZ, damping=d.DAMPING):
        self.follow(fork_path, dt, shake_hz, damping)
        self.body.set_dofs_armature(np.zeros(6))       # Genesis adds extra joint inertia unless told not to
        self.body.set_dofs_position(self.plan[0])

    def step(self, k):
        self.body.control_dofs_force(self.push(k, self.angles(), self.body.get_dofs_velocity().cpu().numpy()))

    def angles(self):
        return self.body.get_dofs_position().cpu().numpy()


def where(body):
    return np.concatenate([body.get_pos().cpu().numpy(), body.get_quat().cpu().numpy()], -1)


def run_many(transfer, mu, mass, shift, dt=0.0005, shake_hz=d.SHAKE_HZ, damping=d.DAMPING, contact_time=None):
    """Side by side: one transfer per entry of mu and mass, and per row of shift (x, y in metres, turn in degrees).
    Gives one log per transfer, one after the other, with a row every millisecond."""
    mu, mass, shift = np.asarray(mu, float), np.asarray(mass, float), np.asarray(shift, float)
    n = len(mu)
    scene, grip = start(d.FRICTION, dt, contact_time=contact_time, many=True)
    add_stands(scene, grip)
    cassette = add_cassette(scene, grip)
    ur = Arm(scene, grip)
    scene.build(n_envs=n)
    for thing in scene.entities:
        thing.set_friction_ratio(np.tile(mu[:, None] / d.FRICTION, (1, thing.n_links)))
    cassette.set_mass(mass)                              # its inertia grows with it
    half = np.radians(shift[:, 2]) / 2
    cassette.set_pos(np.c_[shift[:, :2], np.zeros(n)])
    cassette.set_quat(np.c_[np.cos(half), np.zeros((n, 2)), np.sin(half)])

    steps, every = round(transfer.duration / dt), round(0.001 / dt)
    ur.ready([(0, *transfer.fork(k * dt)) for k in range(steps + 2)], dt, shake_hz, damping)
    log = np.empty((n, steps // every, 21))
    for k in range(1, steps + 1):
        ur.step(k)
        scene.step()
        if k % every == 0:
            log[:, k // every - 1] = np.c_[np.full(n, k * dt), where(cassette), ur.angles(), ur.torque, ur.over]

    def table(rows):
        F = fork_pose(rows[:, 8:14])
        return np.c_[rows[:, 0], F[:, 1:3, 3], rows[:, 1:8], F[:, 0, 3], F[:, :3, :3].reshape(-1, 9), rows[:, 8:]]
    return (table(rows) for rows in log)


def run(transfer, mu=d.FRICTION, mass=d.MASS, shift=(0, 0, 0), **options):
    return next(run_many(transfer, [mu], [mass], [shift], **options))
