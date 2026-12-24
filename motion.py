"""Where the fork should be at every moment.

Each speed profile is defined by the SHAPE of its acceleration. We integrate the
shape twice to get speed and position, then scale it to the distance and time needed.
"""
import numpy as np

U = np.linspace(0, 1, 20001)     # fraction of the move completed in time, t / T


def _shape(kind):
    if kind == "trapezoid":      # speed up 40 %, cruise 20 %, brake 40 %
        return np.where(U < 0.4, 1.0, np.where(U <= 0.6, 0.0, -1.0))
    if kind == "scurve":         # acceleration ramps up, holds, ramps down; then mirrored
        half = lambda w: np.clip(np.minimum(w, 1 - w) / 0.25, 0, 1)
        return np.where(U < 0.5, half(2 * U), -half(2 * U - 1))
    if kind == "quintic":        # second derivative of 10u^3 - 15u^4 + 6u^5
        return 60*U - 180*U**2 + 120*U**3
    raise ValueError(kind)


def _integrate(f):
    return np.concatenate([[0], np.cumsum((f[1:] + f[:-1]) / 2 * np.diff(U))])


class Profile:
    """A move of `distance` in `time`, starting and ending at rest."""
    def __init__(self, kind, distance, time):
        a = _shape(kind)
        v = _integrate(a)
        x = _integrate(v)
        self.distance, self.time = distance, time
        self._x = x / x[-1]
        self.peak_speed = distance / time * np.max(np.abs(v)) / x[-1]
        self.peak_accel = distance / time**2 * np.max(np.abs(a)) / x[-1]

    def position(self, t):
        return self.distance * np.interp(t / self.time, U, self._x)


class Transfer:
    """Insert, lift, carry, lower, withdraw. Only the carry changes between tests."""
    CLEAR = -0.010               # arms travel 10 mm below the bars
    HIGH = 0.030                 # and carry 30 mm above first contact
    OUT = 0.270                  # how far back the fork starts

    def __init__(self, kind, stroke, carry_time):
        self.carry = Profile(kind, stroke, carry_time)
        rise = self.HIGH - self.CLEAR
        # (name, axis, move); axis None means wait
        steps = [("settle", None, 0.3),
                 ("insert", "y", Profile("quintic", self.OUT, 1.0)), ("wait1", None, 0.1),
                 ("lift", "z", Profile("quintic", rise, 1.0)), ("wait2", None, 0.4),
                 ("carry", "y", self.carry), ("wait3", None, 0.5),
                 ("lower", "z", Profile("quintic", -rise, 1.0)), ("wait4", None, 0.2),
                 ("withdraw", "y", Profile("quintic", -self.OUT, 1.0)), ("final", None, 0.5)]
        self.steps, t = [], 0.0
        for name, axis, move in steps:
            length = move if axis is None else move.time
            self.steps.append((name, axis, move, t, t + length))
            t += length
        self.duration = t

    def window(self, name):
        return next((a, b) for n, _, _, a, b in self.steps if n == name)

    def fork(self, t):
        """Fork position (y, z) at time t."""
        p = {"y": -self.OUT, "z": self.CLEAR}
        for _, axis, move, start, _ in self.steps:
            if axis and t > start:
                p[axis] += move.position(min(t - start, move.time))
        return p["y"], p["z"]
