"""Run transfers in Genesis with the real arm carrying the fork, instead of a perfect path.
One transfer, or many side by side that differ in friction, weight and starting position."""
import tempfile
import numpy as np
import genesis as gs
import design as d
import robot
from cell import arm
from run_genesis import start, add_stands, add_cassette

COLUMNS = ("fork_x " + " ".join(f"r{i}{j}" for i in "xyz" for j in "xyz") + " "        # extra columns: fork sideways,
           + " ".join(f"q{i}" for i in range(1, 7)) + " "                              # its rotation, joint angles,
           + " ".join(f"torque{i}" for i in range(1, 7)) + " over").split()            # torques asked for, limit exceeded yet?


class Arm:
    """The arm in the simulator. Make it, build the scene, call ready(), then step(k) once per time step."""
    dofs = None                                        # which of the body's joints are the arm's. None means all

    def __init__(self, scene, grip):
        file = f"{tempfile.mkdtemp()}/arm.urdf"
        open(file, "w").write(robot.urdf())
        self.body = scene.add_entity(gs.morphs.URDF(file=file, pos=robot.BASE[:3, 3], fixed=True), material=grip())

    def ready(self, fork_path, dt, shake_hz=d.SHAKE_HZ, damping=d.DAMPING):
        self.body.set_dofs_armature(np.zeros(6), self.dofs)       # Genesis adds extra joint inertia unless told not to
        self.plan = robot.joint_plan(fork_path)
        self.speed = np.gradient(self.plan, dt, axis=0)
        self.stiff, self.damp = robot.springs(shake_hz, damping)
        # The motors already allow for the arm's own weight. It changes slowly, so work it out every 10 ms.
        rows, every = np.arange(len(self.plan)), round(0.010 / dt)
        some = np.array([robot.dynamics(q)[1] for q in self.plan[::every]])
        self.hold = np.array([np.interp(rows, rows[::every], h) for h in some.T]).T
        self.body.set_dofs_position(self.plan[0], self.dofs)
        self.over = False

    def step(self, k):
        """Send the joint torques for time step k, and note if any joint went over its torque or speed limit."""
        q, speed = self.angles(), self.body.get_dofs_velocity(self.dofs).cpu().numpy()
        self.torque = self.hold[k] + self.stiff * (self.plan[k] - q) + self.damp * (self.speed[k] - speed)
        self.going = speed
        self.over |= ((np.abs(self.torque) > robot.TORQUE_LIMIT) | (np.abs(speed) > robot.SPEED_LIMIT)).any(-1)
        self.body.control_dofs_force(np.clip(self.torque, -robot.TORQUE_LIMIT, robot.TORQUE_LIMIT), self.dofs)

    def worst(self):
        """The joint furthest over its limit right now, and by how much. Only for a single arm."""
        share = np.abs([self.torque / robot.TORQUE_LIMIT, self.going / robot.SPEED_LIMIT])
        kind, joint = np.unravel_index(share.argmax(), share.shape)
        value, limit = ((self.torque, robot.TORQUE_LIMIT), (np.degrees(self.going), np.degrees(robot.SPEED_LIMIT)))[kind]
        return dict(joint=int(joint) + 1, what=("torque", "speed")[kind], unit=("N m", "degrees/s")[kind],
                    value=float(value[joint]), limit=float(limit[joint]))

    def angles(self):
        return self.body.get_dofs_position(self.dofs).cpu().numpy()


def fork_pose(q, base=robot.BASE):
    """Where the fork really is, for one or many sets of joint angles."""
    return arm.links(q, base)[-1] @ robot.FORK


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
