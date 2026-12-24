"""Does the scoring notice when something goes wrong?  python check_score.py   (no simulator needed)
Starts from a perfect transfer, breaks one thing at a time, and checks what the score says."""
import numpy as np
import design as d
from motion import Transfer
from score import score

move = Transfer("trapezoid", d.STROKE, 1.2)
t = np.arange(.001, move.duration, .001)
fork = np.array([move.fork(s) for s in t])
up = np.flatnonzero(fork[:, 1] > 0)
perfect = np.zeros((len(t), 10))
perfect[:, 0], perfect[:, 1:3], perfect[:, 6] = t, fork, 1
perfect[up, 4], perfect[up, 5] = fork[up, 0], fork[up, 1]
perfect[up[-1]:, 4] = d.STROKE
carry, end = [np.searchsorted(t, s) for s in move.window("carry")]
last = len(t) - 1


def broken(rows, column, value):
    log = perfect.copy()
    log[rows, column] += value
    return score(log, move, d.FRICTION)


turned = perfect.copy()
turned[end:, 6], turned[end:, 9] = np.cos(np.pi / 4), np.sin(np.pi / 4)      # a quarter turn
tests = [("nothing wrong", score(perfect, move, d.FRICTION), "placed"),
         ("lands 6 mm off", broken(slice(up[-1], None), 4, .006), "off target"),
         ("lands turned by 90 degrees", score(turned, move, d.FRICTION), "off target"),
         ("floats 20 mm above the fork for 0.1 s", broken(slice(carry, carry + 100), 5, .020), "came loose"),
         ("ends 1.9 mm above the stand", broken(slice(up[-1], None), 5, .0019), "not settled"),
         ("jumps 4 mm in the last 2 ms", broken(slice(last - 1, None), 4, .004), "not settled"),
         ("falls to the floor", broken(slice(up[-1], None), 5, d.FLOOR), "dropped"),
         ("a number is missing", broken(slice(carry, carry + 1), 4, np.nan), "invalid")]
for name, result, want in tests:
    print(f"{name:40s} {result['outcome']}")
    assert result["outcome"] == want, f"expected {want}"
slipped = broken(slice(up[0] + 50, up[0] + 100), 3, .004)["slide_mm"]
print(f"{'slips 4 mm sideways during the lift':40s} slide {slipped:.1f} mm")
assert abs(slipped - 4) < .1
