"""Does the scoring notice when something goes wrong?  python check_score.py   (no simulator needed)
Starts from a perfect transfer or job, breaks one thing at a time, and checks what the score says."""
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
turning = perfect.copy()
angle = np.radians(np.clip((t - t[-1] + .3) / .3, 0, 1) * 3.8 - 1.9)         # from -1.9 to +1.9 degrees while it should stand still
turning[end:, 6], turning[end:, 9] = np.cos(angle[end:] / 2), np.sin(angle[end:] / 2)
tests = [("nothing wrong", score(perfect, move, d.FRICTION), "placed"),
         ("lands 6 mm off", broken(slice(up[-1], None), 4, .006), "off target"),
         ("lands turned by 90 degrees", score(turned, move, d.FRICTION), "off target"),
         ("floats 20 mm above the fork for 0.1 s", broken(slice(carry, carry + 100), 5, .020), "came loose"),
         ("is 200 mm beside the fork for 0.1 s", broken(slice(carry, carry + 100), 3, .200), "came loose"),
         ("still turns slowly on the stand", score(turning, move, d.FRICTION), "not settled"),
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


# The same for the whole job, with four cassettes on the table
import job as whole
from cell import layout as L

plan = whole.Job()
t = np.arange(.002, plan.t, .002)
good = np.zeros((len(t), 55))
good[:, 0], good[:, 1:4], good[:, 19] = t, plan.fork(t), plan.table(t)
good[:, [4, 8, 12]] = 1
for n in range(4):
    a = good[:, 19] - n * np.pi / 2                      # riding round in its box
    cos, sin = np.cos(a), np.sin(a)
    x, y = -L.BOX_OUT, -L.BOX_SIDE
    good[:, 20 + 7 * n:23 + 7 * n] = np.c_[L.ROBOT[0] + cos * x - sin * y, L.ROBOT[1] + sin * x + cos * y, 0 * t + whole.SHELF]
    good[:, 23 + 7 * n], good[:, 26 + 7 * n] = np.cos(a / 2), np.sin(a / 2)
    if n < 2:
        ride = (t > plan.lifts[n]) & (good[:, 3] > 0) & (t < plan.leaves[n])
        good[ride, 20 + 7 * n:23 + 7 * n] = good[ride, 1:4]
        good[ride, 22 + 7 * n] = np.where(t[ride] < plan.carries[n][0], np.maximum(good[ride, 3], whole.SHELF), good[ride, 3])
        after = t > t[ride][-1]
        good[after, 20 + 7 * n:23 + 7 * n] = 0, whole.TARGETS[n], 0
        good[ride | after, 23 + 7 * n:27 + 7 * n] = 1, 0, 0, 0


def spoiled(*changes, stop=None):
    """changes: (from second, to second, column, value to add). stop: when the arm hits a limit and freezes."""
    log = good.copy()
    for start, end, column, value in changes:
        log[(t >= start) & (t < end), column] += value
    if stop:
        k = np.searchsorted(t, stop)
        log[k:, 1:] = log[k, 1:]
        log[k:, 54] = 1
    return whole.score(log, plan)


def names(result):
    return result["outcome"], [r["outcome"] for r in result["cassettes"]], result["shifted"]


end, reach, back = plan.t, plan.enters[0], plan.leaves[0]
quarter = good.copy()
quarter[:, 44], quarter[:, 47] = np.cos((good[:, 19] - np.pi) / 2), np.sin((good[:, 19] - np.pi) / 2)      # cassette 4
tests = [("whole job, nothing wrong", spoiled(), ("placed", ["placed"] * 2, [])),
         ("a waiting cassette is turned 90 degrees", whole.score(quarter, plan), ("placed", ["placed"] * 2, [4])),
         ("a waiting cassette hangs 30 mm up", spoiled((0, end + 1, 43, .030)), ("placed", ["placed"] * 2, [4])),
         ("the fork knocks cassette 1 up, arm stops", spoiled((reach + .5, end + 1, 22, .005), stop=reach + .6),
          ("arm stopped", ["pickup failed", "not reached"], [])),
         ("the arm stops while carrying cassette 1", spoiled(stop=plan.carries[0][0] + 1),
          ("arm stopped", ["over limits", "not reached"], [])),
         ("the arm stops after cassette 1 is delivered", spoiled(stop=back + .1), ("arm stopped", ["placed", "not reached"], [])),
         ("cassette 1 lands 8 mm off, arm stops at 2", spoiled((back - 1.5, end + 1, 21, .008), stop=plan.enters[1] + .5),
          ("arm stopped", ["off target", "pickup failed"], []))]
for name, result, want in tests:
    got = names(result)
    print(f"{name:45s} {got[0]}, {got[1]}, shifted {got[2]}")
    assert got == want, f"expected {want}"
