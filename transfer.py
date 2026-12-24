"""Run and score one transfer:  python transfer.py gazebo trapezoid 1.2 [--mu 0.3] [--dt 0.001]"""
import argparse, json, os, time
import numpy as np
import design as d
from motion import Transfer
from score import COLUMNS, score

p = argparse.ArgumentParser()
p.add_argument("engine", choices=["gazebo", "genesis", "arm"])
p.add_argument("profile", choices=["trapezoid", "scurve", "quintic"])
p.add_argument("time", type=float)
p.add_argument("--mu", type=float, default=d.FRICTION)
p.add_argument("--dt", type=float, help="time step. Default: 0.001, or 0.0005 with the arm")
p.add_argument("--contact_time", type=float, help="Genesis only")
p.add_argument("--shake", type=float, default=d.SHAKE_HZ, help="arm only: slowest shake in Hz")
p.add_argument("--damping", type=float, default=d.DAMPING, help="arm only")
p.add_argument("--cone", default="elliptic", help="Genesis only")
a = p.parse_args()

a.dt = a.dt or (0.0005 if a.engine == "arm" else 0.001)
extra, columns = {}, COLUMNS
if a.engine == "gazebo":
    from run_gazebo import run
elif a.engine == "genesis":
    from run_genesis import run
    extra = dict(cone=a.cone, contact_time=a.contact_time)
else:
    import run_arm
    run, columns = run_arm.run, COLUMNS + run_arm.COLUMNS
    extra = dict(shake_hz=a.shake, damping=a.damping, contact_time=a.contact_time)
move = Transfer(a.profile, d.STROKE, a.time)
clock = time.time()
log = run(move, mu=a.mu, dt=a.dt, **extra)
result = {**vars(a), "wall_seconds": time.time() - clock, **score(log, move, a.mu)}
name = f"{a.engine}_{a.profile}_T{a.time:g}_mu{a.mu:g}_dt{a.dt:g}"
if a.engine == "genesis" and a.contact_time:
    name += f"_ct{a.contact_time:g}"
if a.engine == "arm":
    name += f"_{a.shake:g}Hz_damp{a.damping:g}"
if a.cone != "elliptic":
    name += f"_{a.cone}"
folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs")
os.makedirs(folder, exist_ok=True)
np.savetxt(f"{folder}/{name}.csv", log, delimiter=",", header=",".join(columns), comments="", fmt="%.8g")
json.dump(result, open(f"{folder}/{name}.json", "w"), indent=1, default=float)
print(f"{name}: {result['outcome']}, slide {result['slide_mm']:.2f} mm, predicted {result['predicted_slide_mm']:.2f} mm")
if a.engine == "arm":
    print(f"  peak acceleration {result['peak_accel']:.2f} m/s^2, planned {move.carry.peak_accel:.2f}. "
          f"Slide predicted from the fork's real motion: {result['predicted_from_fork_mm']:.2f} mm")
