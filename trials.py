"""How often does a transfer fail when nobody knows the friction, the load or the exact starting position?

  python trials.py trapezoid 1.2            300 random transfers with the real arm (a few minutes)
  python trials.py trapezoid 1.2 --edges    72 chosen worst cases instead

Every profile gets the same 300 draws, so they can be compared draw by draw. The ranges are my own
assumptions, not measurements, so the failure rates compare profiles. They do not predict a real factory.
"""
import argparse
import itertools
import json
import os
import time
import numpy as np
from scipy.stats import beta
import design as d
from motion import Transfer
from score import score

EMPTY, WAFER = 0.90, 0.0532          # kg: the cassette, and each of up to 25 wafers


def random_cases(n=300, seed=1):
    """Friction 0.15 to 0.40, 0 to 25 wafers, and a start up to 2 mm off in x and in y."""
    draw = np.random.default_rng(seed)
    mu, wafers, x, y = draw.uniform(.15, .40, n), draw.integers(0, 26, n), draw.uniform(-.002, .002, n), draw.uniform(-.002, .002, n)
    return np.c_[mu, wafers, x, y, 0 * mu]


def edge_cases():
    """Every mix of low to high friction, empty to full, and six bad starts: x, y in metres and a turn in degrees."""
    starts = [(0, 0, 0), (.0045, 0, 0), (-.0045, 0, 0), (0, .005, 0), (0, -.005, 0), (0, 0, 1)]
    return np.array([(mu, wafers, *s) for mu, wafers, s in itertools.product((.15, .20, .30, .40), (0, 12, 25), starts)])


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("profile", choices=["trapezoid", "scurve", "quintic"])
    p.add_argument("time", type=float)
    p.add_argument("--edges", action="store_true")
    p.add_argument("--dt", type=float, default=0.0005)
    p.add_argument("--shake", type=float, default=d.SHAKE_HZ, help="slowest shake of the arm in Hz")
    a = p.parse_args()
    from run_arm import run_many
    move, clock = Transfer(a.profile, d.STROKE, a.time), time.time()
    cases = edge_cases() if a.edges else random_cases()
    logs = run_many(move, cases[:, 0], EMPTY + WAFER * cases[:, 1], cases[:, 2:], dt=a.dt, shake_hz=a.shake, contact_time=0.001)
    results = [dict(zip(("friction", "wafers", "start_x", "start_y", "start_turn"), map(float, c)), **score(log, move, c[0]))
               for c, log in zip(cases, logs)]

    n, words = len(results), [r["outcome"] for r in results]
    failed = n - words.count("placed")
    miss = np.array([r["place_error_mm"] for r in results if r["outcome"] == "placed"])
    summary = dict(transfers=n, failed=failed, outcomes={w: words.count(w) for w in sorted(set(words))},
                   hit_back=sum(r.get("hit_back", False) for r in results), hit_side=sum(r.get("hit_side", False) for r in results),
                   placed_error_mm=dict(median=np.median(miss), p95=np.percentile(miss, 95), worst=miss.max()) if len(miss) else None)
    if not a.edges:                      # exact 95% range for the failure rate behind these random draws
        low = beta.ppf(.025, failed, n - failed + 1) if failed else 0
        high = beta.ppf(.975, failed + 1, n - failed) if failed < n else 1
        summary["failure_percent_95"] = [100 * low, 100 * high]
        summary["highest_friction_that_failed"] = max([r["friction"] for r in results if r["outcome"] != "placed"], default=None)
    os.makedirs("runs", exist_ok=True)
    name = f"runs/trials_{'edges_' if a.edges else ''}{a.profile}_T{a.time:g}_dt{a.dt:g}"
    name += f"_{a.shake:g}Hz" if a.shake != d.SHAKE_HZ else ""
    json.dump(dict(profile=a.profile, time=a.time, dt=a.dt, planned_peak=move.carry.peak_accel, **summary, cases=results),
              open(name + ".json", "w"), indent=1, default=float)
    print(f"{name}: {json.dumps(summary, default=lambda v: round(float(v), 2))} ({time.time() - clock:.0f} s)")
