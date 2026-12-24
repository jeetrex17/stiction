"""Run and score one transfer:  python transfer.py gazebo trapezoid 1.2 [--mu 0.3] [--dt 0.001]"""
import argparse, json, os, time
import numpy as np
import design as d
from motion import Transfer
from score import COLUMNS, score

p = argparse.ArgumentParser()
p.add_argument("engine", choices=["gazebo", "genesis"])
p.add_argument("profile", choices=["trapezoid", "scurve", "quintic"])
p.add_argument("time", type=float)
p.add_argument("--mu", type=float, default=d.FRICTION)
p.add_argument("--dt", type=float, default=0.001)
p.add_argument("--contact_time", type=float, help="Genesis only")
p.add_argument("--cone", default="elliptic", help="Genesis only")
a = p.parse_args()

if a.engine == "gazebo":
    from run_gazebo import run
else:
    from run_genesis import run
move = Transfer(a.profile, d.STROKE, a.time)
clock = time.time()
extra = {} if a.engine == "gazebo" else dict(cone=a.cone, contact_time=a.contact_time)
log = run(move, mu=a.mu, dt=a.dt, **extra)
result = {**vars(a), "wall_seconds": time.time() - clock, **score(log, move, a.mu)}
name = f"{a.engine}_{a.profile}_T{a.time:g}_mu{a.mu:g}_dt{a.dt:g}"
if a.engine == "genesis" and a.contact_time:
    name += f"_ct{a.contact_time:g}"
if a.cone != "elliptic":
    name += f"_{a.cone}"
folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs")
os.makedirs(folder, exist_ok=True)
np.savetxt(f"{folder}/{name}.csv", log, delimiter=",", header=",".join(COLUMNS), comments="", fmt="%.8g")
json.dump(result, open(f"{folder}/{name}.json", "w"), indent=1, default=float)
print(f"{name}: {result['outcome']}, slide {result['slide_mm']:.2f} mm, predicted {result['predicted_slide_mm']:.2f} mm")
