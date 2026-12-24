"""UR10e forward and inverse kinematics. Joint offsets come from Universal Robots' own file."""
import numpy as np

HALF = np.pi / 2
# Joint origins (xyz, rpy) from assets/ur10e/default_kinematics.yaml. Every joint turns about its z.
JOINTS = [((0, 0, .1807), (0, 0, 0)), ((0, 0, 0), (HALF, 0, 0)), ((-.6127, 0, 0), (0, 0, 0)),
          ((-.57155, 0, .17415), (0, 0, 0)), ((0, -.11985, 0), (HALF, 0, 0)), ((0, .11655, 0), (HALF, np.pi, np.pi))]
# Where each visual mesh sits in its link, from visual_parameters.yaml
MESHES = {"base": ((0, 0, 0), (0, 0, np.pi)), "shoulder": ((0, 0, 0), (0, 0, np.pi)),
          "upperarm": ((0, 0, .1762), (HALF, 0, -HALF)), "forearm": ((0, 0, .0393), (HALF, 0, -HALF)),
          "wrist1": ((0, 0, -.135), (HALF, 0, 0)), "wrist2": ((0, 0, -.12), (0, 0, 0)),
          "wrist3": ((0, -.0005, -.1168), (HALF, 0, 0))}


def pose(xyz, rpy):
    (a, b, c), (d, e, f) = np.cos(rpy), np.sin(rpy)
    T = np.eye(4)
    T[:3, :3] = [[c*b, c*e*d - f*a, c*e*a + f*d], [f*b, f*e*d + c*a, f*e*a - c*d], [-e, b*d, b*a]]
    T[:3, 3] = xyz
    return T


def links(q, base):
    """World pose of the base and the six moving links. The last one is the flange.
    q can be one set of joint angles, or an array of many sets."""
    out = [base]
    for (xyz, rpy), angle in zip(JOINTS, np.moveaxis(np.asarray(q), -1, 0)):
        turn = np.zeros(angle.shape + (4, 4))
        turn[..., 0, 0] = turn[..., 1, 1] = np.cos(angle)
        turn[..., 1, 0], turn[..., 0, 1] = np.sin(angle), -np.sin(angle)
        turn[..., 2, 2] = turn[..., 3, 3] = 1
        out.append(out[-1] @ pose(xyz, rpy) @ turn)
    return out


def solve(target, seed, base, steps=300):
    """Damped least squares: nudge the joints until the flange reaches the target pose."""
    q = np.array(seed, float)
    for _ in range(steps):
        L = links(q, base)
        now = L[-1]
        turn = sum(np.cross(now[:3, i], target[:3, i]) for i in range(3)) / 2
        error = np.r_[target[:3, 3] - now[:3, 3], turn]
        if np.linalg.norm(error) < 1e-7:
            break
        J = np.array([np.r_[np.cross(l[:3, 2], now[:3, 3] - l[:3, 3]), l[:3, 2]] for l in L[1:]]).T
        q += np.clip(J.T @ np.linalg.solve(J @ J.T + 1e-5 * np.eye(6), error), -.2, .2)
    return (q + np.pi) % (2 * np.pi) - np.pi, np.linalg.norm(error)
