"""Rerun the published results and compare:  python check.py gazebo   (or genesis, or arm)
Add  save  at the end to store the new numbers in results/ instead."""
import json
import os
import sys
import design as d
from motion import Transfer
from score import score

CASES = [("trapezoid", .9, .3), ("trapezoid", .8, .3), ("trapezoid", .7, .3), ("scurve", .95, .3),
         ("quintic", .95, .3), ("trapezoid", .8, .2)]
engine, save = sys.argv[1], "save" in sys.argv
if engine == "gazebo":
    from run_gazebo import run
elif engine == "genesis":
    from run_genesis import run
else:
    from run_arm import run
    CASES = [("trapezoid", .8, .3), ("trapezoid", .9, .3), ("trapezoid", 1, .3), ("scurve", .95, .3)]

path = f"{os.path.dirname(os.path.abspath(__file__))}/results/{engine}.json"
saved = {} if save else json.load(open(path))
bad = 0
for kind, time, mu in CASES:
    move = Transfer(kind, d.STROKE, time)
    r = score(run(move, mu=mu), move, mu)
    name = f"{kind} {time:g} s, friction {mu:g}"
    line = f"{name:30s} {r['outcome']:10s} slide {r['slide_mm']:6.2f} mm, predicted {r['predicted_slide_mm']:6.2f}"
    if save:
        saved[name] = {k: v if isinstance(v, (str, bool)) else round(float(v), 3) for k, v in r.items()}
    else:
        old, fell = saved[name], r["outcome"] == "dropped"             # where a dropped cassette rolls to is chance
        same = old["outcome"] == r["outcome"] and abs(old["peak_accel"] / r["peak_accel"] - 1) < .02 and (
            fell or max(abs(old[k] - r[k]) for k in ("slide_mm", "place_error_mm")) < .05)
        bad += not same
        line += "  same as published" if same else "  CHANGED"
    print(line, flush=True)
if save:
    json.dump(saved, open(path, "w"), indent=1)
sys.exit(bad)
