"""
Rotations of the simulated hand, numpy only.

A turn is a rotation vector phi (axis * angle, rad, in the hand's world frame), the rotation
exp([phi]x). At rest the hand frame is aligned with the world frame (timeline.py composes the
turns of the units).

Quaternions are (x, y, z, w), as in ROS messages.
"""
from __future__ import annotations

import math
from typing import Sequence

import numpy as np

SMALL = 1e-8  # rad; below it the series expansions are used


def skew(v: Sequence[float]) -> np.ndarray:
    """Return the cross-product matrix [v]x."""
    x, y, z = (float(c) for c in v)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def quat_from_rotvec(phi: Sequence[float]) -> np.ndarray:
    """Return the unit quaternion (x, y, z, w) of the rotation vector phi."""
    phi = np.asarray(phi, float)
    angle = float(np.linalg.norm(phi))
    if angle < SMALL:
        return np.array([0.5 * phi[0], 0.5 * phi[1], 0.5 * phi[2], 1.0]) / math.sqrt(
            1.0 + 0.25 * angle * angle)
    s = math.sin(0.5 * angle) / angle
    return np.array([phi[0] * s, phi[1] * s, phi[2] * s, math.cos(0.5 * angle)])


def rotvec_from_quat(q: Sequence[float]) -> np.ndarray:
    """Return the rotation vector (angle in [0, pi]) of the unit quaternion q (x, y, z, w)."""
    q = np.asarray(q, float)
    q = q / np.linalg.norm(q)
    if q[3] < 0.0:
        q = -q
    v = q[:3]
    s = float(np.linalg.norm(v))
    if s < SMALL:
        return 2.0 * v
    return v * (2.0 * math.atan2(s, q[3]) / s)


def matrix_from_quat(q: Sequence[float]) -> np.ndarray:
    """Return the rotation matrix of the unit quaternion q (x, y, z, w)."""
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def quat_multiply(a: Sequence[float], b: Sequence[float]) -> np.ndarray:
    """Return the Hamilton product a * b of quaternions (x, y, z, w): first b, then a."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def quat_conjugate(q: Sequence[float]) -> np.ndarray:
    """Return the inverse of a unit quaternion (x, y, z, w)."""
    return np.array([-q[0], -q[1], -q[2], q[3]], float)


def angle_between(a: Sequence[float], b: Sequence[float]) -> float:
    """Return the angle (rad, [0, pi]) of the rotation between unit quaternions a and b."""
    return float(np.linalg.norm(rotvec_from_quat(quat_multiply(b, quat_conjugate(a)))))


def slerp(a: Sequence[float], b: Sequence[float], u: float) -> np.ndarray:
    """Interpolate spherically from a (u = 0) to b (u = 1), the short way round."""
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    if float(np.dot(a, b)) < 0.0:
        b = -b
    delta = rotvec_from_quat(quat_multiply(b, quat_conjugate(a)))
    return quat_multiply(quat_from_rotvec(u * delta), a)
