"""Turn a recorded run into numbers. The same code scores both simulators."""
import numpy as np
import design as d

COLUMNS = "t fork_y fork_z x y z qw qx qy qz".split()


def rotation(q):
    w, x, y, z = q.T
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]]).transpose(2, 0, 1)


def predicted_slide(transfer, mu, dt=1e-4):
    """One-dimensional Coulomb friction: how far should the cassette slide on the fork?
    If it slides back far enough to reach the heel, the heel stops it."""
    heel = d.HEEL_FRONT + d.BODY[1] / 2       # negative: 18 mm behind the cassette
    t = np.arange(0, transfer.carry.time + 0.5, dt)
    x = np.array([transfer.carry.position(min(s, transfer.carry.time)) for s in t])
    v_fork = np.gradient(x, dt)
    v, rel, peak, grip = 0.0, 0.0, 0.0, mu * d.G * dt
    for vf in v_fork:
        v += np.clip(vf - v, -grip, grip)     # friction can change the speed by at most mu*g*dt
        rel += (v - vf) * dt
        if rel < heel:
            rel, v = heel, vf
        peak = max(peak, abs(rel))
    return peak


def score(log, transfer, mu):
    assert np.isfinite(log).all(), "the simulation blew up"
    t = log[:, 0]
    start, end = transfer.window("carry")
    during = (t >= start) & (t <= end + 0.45)            # carry plus settling, before lowering starts
    R = rotation(log[:, 6:10])

    # Follow the middle of the bars' undersides. On a perfect carry it stays above the fork's reference point.
    contact = log[:, 3:6] + R @ np.array([0, 0, d.BAR_BOTTOM])
    rel = (contact - np.c_[0 * t, log[:, 1], d.BAR_BOTTOM + log[:, 2]]) * 1000
    slide = np.linalg.norm(rel[during, :2], axis=1)

    # Friction use U from the fork's measured acceleration (10 ms average)
    dt = t[1] - t[0]
    v = np.gradient(log[:, 1], dt)
    n = max(1, round(0.010 / dt))
    a = np.gradient(np.convolve(v, np.ones(n) / n, "same"), dt)

    # The whole run counts for tilt and turn, because a drop happens after the carry
    tilt = np.degrees(np.arccos(np.clip(R[:, 2, 2], -1, 1)))
    turn = np.degrees(np.abs(np.arctan2(R[:, 1, 0], R[:, 0, 0])))
    miss = np.linalg.norm(log[-1, 3:5] - [0, d.STROKE])
    standing = abs(log[-1, 5]) < 0.002 and tilt[-1] < 1
    outcome = "dropped" if not standing else "placed" if miss < d.PLACE_TOLERANCE else "off target"
    return dict(outcome=outcome,
                slide_mm=slide.max(), predicted_slide_mm=predicted_slide(transfer, mu) * 1000,
                furthest_back_mm=rel[during, 1].min(), furthest_forward_mm=rel[during, 1].max(),
                largest_gap_mm=np.abs(rel[during, 2]).max(),
                peak_accel=np.max(np.abs(a[during])), max_U=np.max(np.abs(a[during])) / (mu * d.G),
                peak_tilt_deg=tilt.max(), peak_turn_deg=turn.max(), place_error_mm=miss * 1000,
                tracking_error_mm=np.max(np.abs(
                    log[:, 1:3] - np.array([transfer.fork(s) for s in t]))) * 1000)
