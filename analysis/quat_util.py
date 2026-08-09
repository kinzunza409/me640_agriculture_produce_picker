#!/usr/bin/env python3
"""Small vectorised quaternion helpers shared by the eval analysis scripts.

Convention throughout: XYZW ordering, as published by ROS and as written by
denoise_chassis_pose.py / extract_odom.py.
"""
import numpy as np


def quat_norm(q):
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def quat_mul(a, b):
    ax, ay, az, aw = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    bx, by, bz, bw = b[..., 0], b[..., 1], b[..., 2], b[..., 3]
    return np.stack([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ], axis=-1)


def quat_conj(q):
    return np.stack([-q[..., 0], -q[..., 1], -q[..., 2], q[..., 3]], axis=-1)


def quat_rot(q, v):
    """Rotate v by q (both broadcastable)."""
    u, w = q[..., :3], q[..., 3:4]
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


def quat_angle(q):
    """Rotation magnitude of each quaternion, in degrees, in [0, 180]."""
    q = quat_norm(np.atleast_2d(q))
    return np.degrees(2.0 * np.arctan2(np.linalg.norm(q[:, :3], axis=1), np.abs(q[:, 3])))


def quat_dist(a, b):
    """Angle between two rotations, in degrees."""
    return quat_angle(quat_mul(quat_conj(np.atleast_2d(a)), np.atleast_2d(b)))


def quat_to_rpy(q):
    """XYZW -> roll/pitch/yaw degrees, ZYX convention. Matches both CSV writers."""
    q = quat_norm(np.atleast_2d(q))
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.degrees(np.stack([roll, pitch, yaw], axis=-1))


def hemisphere(q):
    """Force successive quaternions onto one hemisphere (q and -q are equal)."""
    q = q.copy()
    flip = np.cumsum(np.sum(q[1:] * q[:-1], axis=1) < 0) % 2
    q[1:][flip == 1] *= -1
    return q


def mean_quat(q):
    """Average of a tight cluster of quaternions (nlerp-style; not for wide spreads)."""
    return quat_norm(hemisphere(quat_norm(np.atleast_2d(q))).mean(axis=0))


def quat_to_mat(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mat_to_quat(m):
    tr = np.trace(m)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        return np.array([(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s,
                         (m[1, 0] - m[0, 1]) / s, 0.25 * s])
    i = int(np.argmax(np.diag(m)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k]) * 2
    q = np.empty(4)
    q[3] = (m[k, j] - m[j, k]) / s
    q[i] = 0.25 * s
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    return q


def slerp_series(t_src, q_src, t_dst):
    """Interpolate a quaternion series onto new timestamps (nlerp, hemisphere-safe).

    nlerp rather than true slerp: adjacent samples here are a few ms and well
    under a degree apart, where the two agree to far below the measurement noise.
    """
    q_src = hemisphere(quat_norm(q_src))
    idx = np.clip(np.searchsorted(t_src, t_dst) - 1, 0, len(t_src) - 2)
    t0, t1 = t_src[idx], t_src[idx + 1]
    a = np.clip((t_dst - t0) / np.where(t1 > t0, t1 - t0, 1.0), 0.0, 1.0)[:, None]
    q0, q1 = q_src[idx], q_src[idx + 1]
    q1 = np.where(np.sum(q0 * q1, axis=1, keepdims=True) < 0, -q1, q1)
    return quat_norm((1 - a) * q0 + a * q1)
