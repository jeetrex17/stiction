"""Is the arm model right?  python check_arm.py   (Genesis)
1. Do my masses and gravity give the same mass matrix as the simulator?
2. Pull the arm 1 mrad off its pose and let go. Does it ring at the frequency the model says?
The springs never change, so the empty arm shakes at 15 Hz only in its reference pose."""
import tempfile
import numpy as np
import genesis as gs
import design as d
import robot
from cell import layout as L
from motion import Transfer
from run_genesis import start

DT = .0005
scene, grip = start(d.FRICTION, DT)
file = f"{tempfile.mkdtemp()}/arm.urdf"
open(file, "w").write(robot.urdf())
ur = scene.add_entity(gs.morphs.URDF(file=file, pos=robot.BASE[:3, 3], fixed=True), material=grip())
scene.build()
ur.set_dofs_armature(np.zeros(6))
K, C = robot.springs()
path = robot.joint_plan([(0, y, Transfer.CLEAR) for y in np.linspace(0, d.STROKE, 20)])

for name, q0 in (("reference pose", np.array(L.START)), ("start of the carry", path[0]), ("end of the carry", path[-1])):
    M, hold = robot.dynamics(q0)
    ur.set_dofs_position(q0)
    ur.set_dofs_velocity(np.zeros(6))
    scene.step()
    error = np.abs(ur.get_mass_mat().cpu().numpy() - M).max()

    values, shapes = np.linalg.eig(np.linalg.solve(M, np.diag(K)))
    slowest, model = shapes[:, values.real.argmin()].real, np.sqrt(values.real.min()) / (2 * np.pi)
    ur.set_dofs_position(q0 + .001 * slowest)
    ur.set_dofs_velocity(np.zeros(6))
    y = []
    for _ in range(2000):
        q, speed = ur.get_dofs_position().cpu().numpy(), ur.get_dofs_velocity().cpu().numpy()
        ur.control_dofs_force(hold + K * (q0 - q) - C * speed)
        scene.step()
        y.append((q - q0) @ slowest)
    y = np.array(y)
    rising = np.flatnonzero((y[:-1] < 0) & (y[1:] >= 0))
    hz = 1 / np.diff(rising).mean() / DT
    print(f"{name:18s}  mass matrix off by at most {error:.1e} kg m^2, rings at {hz:.2f} Hz, model says {model:.2f} Hz")
    assert error < 1e-6 and abs(hz / model - 1) < .02
