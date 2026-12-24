"""Turn a recorded run into numbers. The same code scores every kind of run."""
import numpy as np
import design as d

COLUMNS = "t fork_y fork_z x y z qw qx qy qz".split()


def rotation(q):
    w, x, y, z = q.T
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]]).transpose(2, 0, 1)


def slide_for(x, mu, dt, offset=0.0):
    """One-dimensional Coulomb friction: how far does the cassette slide on a fork that moves along x?
    If it slides back far enough to reach the heel, the heel stops it. offset: how far forward it starts."""
    heel = d.HEEL_FRONT + d.BODY[1] / 2 - offset          # negative: 18 mm behind a centred cassette
    v_fork = np.gradient(x, dt)
    v, rel, peak, grip = v_fork[0], 0.0, 0.0, mu * d.G * dt
    for vf in v_fork:
        v += np.clip(vf - v, -grip, grip)     # friction can change the speed by at most mu*g*dt
        rel += (v - vf) * dt
        if rel < heel:
            rel, v = heel, vf
        peak = max(peak, abs(rel))
    return peak


def predicted_slide(transfer, mu, dt=1e-4):
    """The hand calculation for a fork that follows the plan perfectly."""
    t = np.arange(0, transfer.carry.time + 0.5, dt)
    return slide_for(transfer.carry.position(np.minimum(t, transfer.carry.time)), mu, dt)


def on_fork(cassette, fork, F, point=(0, 0, d.BAR_BOTTOM)):
    """How far a point of the cassette is from its place on the fork, in mm, along the fork's own x, y and z.
    Normally the middle of the bars' undersides. On a perfect carry it stays above the fork's reference point."""
    point = np.array(point)
    gap = cassette[:, :3] + rotation(cassette[:, 3:]) @ point - fork - F @ point
    return (gap[:, None] @ F)[:, 0] * 1000


def ride(t, cassette, fork, F, shelf=0.0):
    """What happened between leaving the shelf and touching the stand, seen from the fork.
    cassette: position and quaternion. fork, F: the fork's position and rotation."""
    rel = on_fork(cassette, fork, F)

    # Do the bars lie on the rails? Both ends of each bar must be over its rail and less than 1 mm above it.
    # The ride starts when they do and the cassette is off the shelf. Being knocked upward is no ride.
    x, y = (d.BODY[0] + d.BAR[0]) / 2, d.BAR[1] / 2
    ends = np.abs([on_fork(cassette, fork, F, (side, end, d.BAR_BOTTOM)) for side in (-x, x) for end in (-y, y)])
    on_rails = (ends < [d.GAP * 1000 + 1, y * 1000, 1]).all(axis=(0, 2))
    up = np.flatnonzero((cassette[:, 2] > shelf + 2e-4) & on_rails)
    if not len(up):
        return None
    down = np.flatnonzero(cassette[up[0]:, 2] <= 2e-4)
    on = slice(up[0], up[0] + down[0] if len(down) else None)
    rel = rel[on]
    heel = (d.HEEL_FRONT + d.BODY[1] / 2) * 1000
    return dict(on=on, slide_mm=np.linalg.norm(rel[:, :2] - rel[0, :2], axis=1).max(),
                furthest_back_mm=rel[:, 1].min(), furthest_forward_mm=rel[:, 1].max(),
                largest_gap_mm=np.abs(rel[:, 2]).max(), stayed_on=bool(on_rails[on].all()),
                hit_back=bool(rel[:, 1].min() < heel + 0.1), hit_side=bool(np.abs(rel[:, 0]).max() > d.GAP * 1000 - 0.1))


def landing(t, cassette, y):
    """Is the cassette standing on the stand at y, still, flat and straight? Uses the last 0.3 s, when the fork has gone."""
    last = cassette[t > t[-1] - 0.3]
    R = rotation(last[:, 3:])
    tilt = np.degrees(np.arccos(np.clip(R[:, 2, 2], -1, 1))).max()
    turn = np.degrees(np.arctan2(R[:, 1, 0], R[:, 0, 0]))
    miss = np.linalg.norm(last[:, :2] - [0, y], axis=1).max()
    if last[-1, 2] < -0.002:
        outcome = "dropped"
    elif np.abs(last[:, 2]).max() > 5e-4 or tilt > 0.5 or np.ptp(last[:, :3], axis=0).max() > 1e-4 or np.ptp(turn) > 0.1:
        outcome = "not settled"
    else:
        outcome = "placed" if miss < d.PLACE_TOLERANCE and np.abs(turn).max() < d.TURN_TOLERANCE else "off target"
    return dict(outcome=outcome, place_error_mm=miss * 1000, final_turn_deg=np.abs(turn).max())


def judge(ridden, landed, over=False):
    """One word for the whole transfer. A good landing does not excuse a bad ride."""
    if over:
        return "over limits"                             # the arm needed more torque or speed than it has
    if ridden is None:
        return "never lifted"
    if landed["outcome"] == "placed" and not ridden["stayed_on"]:
        return "came loose"
    return landed["outcome"]


def score(log, transfer, mu):
    if not np.isfinite(log).all() or (np.diff(log[:, 0]) <= 0).any():
        return dict(outcome="invalid")
    t, cassette = log[:, 0], log[:, 3:10]
    if log.shape[1] > 10:                                # run_arm.py: this fork can also sway and tilt
        fork, F, over = np.c_[log[:, 10], log[:, 1:3]], log[:, 11:20].reshape(-1, 3, 3), log[-1, 32] > 0
    else:
        fork, F, over = np.c_[0 * t, log[:, 1:3]], np.tile(np.eye(3), (len(t), 1, 1)), False
    ridden, landed = ride(t, cassette, fork, F), landing(t, cassette, d.STROKE)
    if ridden is None:
        return dict(landed, outcome=judge(ridden, landed, over))

    # The fork's acceleration along the carry, averaged over 10 ms
    start, end = transfer.window("carry")
    during = (t >= start) & (t <= end + 0.45)            # carry plus settling, before lowering starts
    dt = t[1] - t[0]
    n = max(1, round(0.010 / dt))
    a = np.gradient(np.convolve(np.gradient(log[:, 1], dt), np.ones(n) / n, "same"), dt)
    peak = np.max(np.abs(a[during]))
    offset = cassette[0, 1]
    ridden.pop("on")
    return dict(landed, outcome=judge(ridden, landed, over), **ridden,
                predicted_slide_mm=predicted_slide(transfer, mu) * 1000,
                predicted_from_fork_mm=slide_for(log[during, 1], mu, dt, offset) * 1000,
                peak_accel=peak, max_U=peak / (mu * d.G),
                tracking_error_mm=np.max(np.abs(log[:, 1:3] - np.array([transfer.fork(s) for s in t]))) * 1000)
