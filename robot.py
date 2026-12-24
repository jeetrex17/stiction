"""The UR10e as a machine: masses, gravity, torque limits and joints that flex a little.

The motors follow the planned joint angles exactly. Between each motor and its link sits a
gearbox, modelled as a stiff spring with some damping. That spring is what makes the arm shake.
"""
import numpy as np
import design as d
from cell import arm, layout as L

# Mass, centre of mass and inertia (xx xy xz yy yz zz) of each link, and how far the inertia's
# axes are turned about x. From cell/ur10e/physical_parameters.yaml.
H = np.pi / 2
LINKS = [(7.369, (.021, -.027, 0), (.03408, .00002, -.00425, .03529, .00008, .02156), H),
         (13.051, (-.2327, 0, .158), (.02814, .00005, -.01561, .77068, .00002, .76943), 0),
         (3.989, (-.33155, 0, .068), (.01014, .00008, .00916, .30928, 0, .30646), 0),
         (2.1, (0, -.018, .007), (.00296, -.00001, 0, .00222, -.00024, .00258), H),
         (1.98, (0, .018, -.007), (.00296, -.00001, 0, .00222, -.00024, .00258), -H),
         (.615, (0, 0, -.026), (.0004, 0, 0, .00041, 0, .00034), 0)]
TORQUE_LIMIT = np.array([330, 330, 150, 54, 54, 54.])       # N m, both from cell/ur10e/joint_limits.yaml
SPEED_LIMIT = np.radians([120, 120, 180, 180, 180, 180])

BASE = arm.pose(L.ROBOT, (0, 0, 0))
GRIP = arm.pose(L.FLANGE, (-H, 0, 0))                       # the flange, seen from the fork
FORK = np.linalg.inv(GRIP)                                  # the fork, seen from the flange


def body(mass, com, i, turn):
    """Mass, centre of mass and inertia matrix in the link's own axes."""
    R = arm.pose((0, 0, 0), (turn, 0, 0))[:3, :3]
    xx, xy, xz, yy, yz, zz = i
    return mass, np.array(com), R @ np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]) @ R.T


BODIES = [body(*link) for link in LINKS]
TOOL = d.TOOL_MASS, np.array(d.TOOL_COM), np.diag(d.box_inertia(d.TOOL_MASS, d.TOOL_SIZE))      # fork and mount


def joint_plan(fork_path):
    """Joint angles that put the fork at each (x, y, z) in the list."""
    q, out = L.START, []
    for point in fork_path:
        q, error = arm.solve(arm.pose(point, (0, 0, 0)) @ GRIP, q, BASE)
        assert error < 1e-6, f"arm cannot reach {point}"
        out.append(q)
    return np.unwrap(out, axis=0)


def dynamics(q):
    """Mass matrix M and the joint torques that hold the arm up against gravity."""
    frames = arm.links(q, BASE)
    M, hold = np.zeros((6, 6)), np.zeros(6)
    for i, (T, (mass, com, I)) in enumerate(zip([*frames[1:], frames[-1] @ FORK], [*BODIES, TOOL])):
        R, c = T[:3, :3], T[:3, :3] @ com + T[:3, 3]
        move, spin = np.zeros((3, 6)), np.zeros((3, 6))     # how each joint moves and turns this body
        for j in range(min(i + 1, 6)):
            axis = frames[j + 1][:3, 2]
            move[:, j], spin[:, j] = np.cross(axis, c - frames[j + 1][:3, 3]), axis
        M += mass * move.T @ move + spin.T @ R @ I @ R.T @ spin
        hold += mass * d.G * move[2]
    return M, hold


def springs(shake_hz=d.SHAKE_HZ, damping=d.DAMPING):
    """Stiffness K and damping C of each joint, the same for every move. Bigger gearboxes are stiffer, so K follows
    the torque limits, scaled until the empty arm's slowest shake is at shake_hz in the reference pose L.START."""
    M, _ = dynamics(L.START)
    slowest = np.linalg.eigvals(np.linalg.solve(M, np.diag(TORQUE_LIMIT))).real.min()
    K = TORQUE_LIMIT * (2 * np.pi * shake_hz)**2 / slowest
    return K, 2 * damping * np.sqrt(K * np.diag(M))


class Motors:
    """The torque of each joint at every time step. Both simulators use this, so they get the same arm."""
    def follow(self, fork_path, dt, shake_hz=d.SHAKE_HZ, damping=d.DAMPING):
        self.plan = joint_plan(fork_path)
        self.speed = np.gradient(self.plan, dt, axis=0)
        self.stiff, self.damp = springs(shake_hz, damping)
        # The motors already allow for the arm's own weight. It changes slowly, so work it out every 10 ms.
        rows, every = np.arange(len(self.plan)), round(0.010 / dt)
        some = np.array([dynamics(q)[1] for q in self.plan[::every]])
        self.hold = np.array([np.interp(rows, rows[::every], h) for h in some.T]).T
        self.over = False

    def push(self, k, q, speed):
        """Joint torques for time step k. Notes if any joint went over its torque or speed limit."""
        self.torque = self.hold[k] + self.stiff * (self.plan[k] - q) + self.damp * (self.speed[k] - speed)
        self.going = speed
        self.over |= ((np.abs(self.torque) > TORQUE_LIMIT) | (np.abs(speed) > SPEED_LIMIT)).any(-1)
        return np.clip(self.torque, -TORQUE_LIMIT, TORQUE_LIMIT)

    def worst(self):
        """The joint furthest over its limit right now, and by how much. Only for a single arm."""
        share = np.abs([self.torque / TORQUE_LIMIT, self.going / SPEED_LIMIT])
        kind, joint = np.unravel_index(share.argmax(), share.shape)
        value, limit = ((self.torque, TORQUE_LIMIT), (np.degrees(self.going), np.degrees(SPEED_LIMIT)))[kind]
        return dict(joint=int(joint) + 1, what=("torque", "speed")[kind], unit=("N m", "degrees/s")[kind],
                    value=float(value[joint]), limit=float(limit[joint]))


def fork_pose(q, base=BASE):
    """Where the fork really is, for one or many sets of joint angles."""
    return arm.links(q, base)[-1] @ FORK


def parts():
    """The arm and fork as simulator links, starting from a link called base. Only the fork can touch things."""
    def inertial(mass, com, I):                             # Genesis ignores a rotated inertia, so give it none
        values = zip("ixx ixy ixz iyy iyz izz".split(), I[np.triu_indices(3)])
        return (f'<inertial><origin xyz="{com[0]} {com[1]} {com[2]}"/><mass value="{mass}"/><inertia '
                + " ".join(f'{n}="{v:.10g}"' for n, v in values) + '/></inertial>')

    def origin(xyz, rpy):
        return '<origin xyz="%.10g %.10g %.10g" rpy="%.10g %.10g %.10g"/>' % (*xyz, *rpy)

    s = '<link name="base"/>'
    for i, (link, place) in enumerate(zip(BODIES, arm.JOINTS), 1):
        parent = f"link{i - 1}" if i > 1 else "base"
        s += (f'<link name="link{i}">{inertial(*link)}</link><joint name="joint{i}" type="revolute"><parent link="{parent}"/>'
              f'<child link="link{i}"/>{origin(*place)}<axis xyz="0 0 1"/>'
              f'<limit lower="-6.3" upper="6.3" effort="{TORQUE_LIMIT[i - 1]}" velocity="10"/></joint>')
    boxes = "".join(f'<collision name="{name}">{origin(c, (0, 0, 0))}<geometry><box size="{b[0]} {b[1]} {b[2]}"/></geometry></collision>'
                    for name, c, b in d.fork_boxes())
    s += f'<link name="fork">{inertial(*TOOL)}{boxes}</link>'
    return s + (f'<joint name="grip" type="fixed"><parent link="link6"/><child link="fork"/>{origin(FORK[:3, 3], (H, 0, 0))}'
                '</joint>')


def urdf():
    return f'<robot name="arm">{parts()}</robot>'
