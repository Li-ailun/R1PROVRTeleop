#!/usr/bin/env python3
"""Pure math safety helpers for the Phase-3 RelaxedIK command bridge.

No ROS publishers and no robot commands live here.
"""

from __future__ import annotations

import math
import numpy as np

from vr_mapper_math import Pose, normalize_quaternion_xyzw, quaternion_multiply_xyzw


def _quat_shortest(q) -> np.ndarray:
    q = normalize_quaternion_xyzw(q)
    if q[3] < 0.0:
        q = -q
    return q


def quaternion_angle_rad(q) -> float:
    """Shortest rotation angle represented by q, in [0, pi]."""
    q = _quat_shortest(q)
    w = float(np.clip(q[3], -1.0, 1.0))
    return 2.0 * math.acos(w)


def quaternion_conjugate(q) -> np.ndarray:
    q = normalize_quaternion_xyzw(q)
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=np.float64)


def quaternion_relative(q_from, q_to) -> np.ndarray:
    """Return q_rel such that R_to = R_rel * R_from."""
    return _quat_shortest(
        quaternion_multiply_xyzw(q_to, quaternion_conjugate(q_from))
    )


def quaternion_slerp(q0, q1, fraction: float) -> np.ndarray:
    """Shortest-path SLERP for xyzw quaternions."""
    q0 = normalize_quaternion_xyzw(q0)
    q1 = normalize_quaternion_xyzw(q1)
    t = float(np.clip(fraction, 0.0, 1.0))

    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = float(np.clip(dot, -1.0, 1.0))

    if dot > 0.9995:
        q = q0 + t * (q1 - q0)
        return normalize_quaternion_xyzw(q)

    theta_0 = math.acos(dot)
    sin_theta_0 = math.sin(theta_0)
    theta = theta_0 * t
    s0 = math.sin(theta_0 - theta) / sin_theta_0
    s1 = math.sin(theta) / sin_theta_0
    return normalize_quaternion_xyzw(s0 * q0 + s1 * q1)


def clamp_delta_pose(
    delta: Pose,
    *,
    max_translation_m: float,
    max_rotation_rad: float,
) -> Pose:
    """Clamp a spatial delta to a spherical translation and angular envelope."""
    p = np.asarray(delta.position, dtype=np.float64).reshape(3).copy()
    q = _quat_shortest(delta.quaternion_xyzw)

    p_norm = float(np.linalg.norm(p))
    if max_translation_m < 0.0 or max_rotation_rad < 0.0:
        raise ValueError("limits must be non-negative")
    if p_norm > max_translation_m and p_norm > 1e-12:
        p *= max_translation_m / p_norm

    angle = quaternion_angle_rad(q)
    if angle > max_rotation_rad and angle > 1e-12:
        q = quaternion_slerp([0.0, 0.0, 0.0, 1.0], q, max_rotation_rad / angle)

    return Pose(position=p, quaternion_xyzw=q)


def pose_distance(a: Pose, b: Pose) -> tuple[float, float]:
    """Return translation distance [m] and shortest orientation distance [rad]."""
    dp = np.asarray(b.position, dtype=np.float64) - np.asarray(a.position, dtype=np.float64)
    q_rel = quaternion_relative(a.quaternion_xyzw, b.quaternion_xyzw)
    return float(np.linalg.norm(dp)), quaternion_angle_rad(q_rel)


def slew_pose(
    current: Pose,
    desired: Pose,
    *,
    max_translation_step_m: float,
    max_rotation_step_rad: float,
) -> Pose:
    """Move current toward desired by bounded position/orientation increments."""
    if max_translation_step_m < 0.0 or max_rotation_step_rad < 0.0:
        raise ValueError("slew limits must be non-negative")

    p0 = np.asarray(current.position, dtype=np.float64).reshape(3)
    p1 = np.asarray(desired.position, dtype=np.float64).reshape(3)
    dp = p1 - p0
    dist = float(np.linalg.norm(dp))
    if dist <= max_translation_step_m or dist < 1e-12:
        p = p1.copy()
    else:
        p = p0 + dp * (max_translation_step_m / dist)

    q0 = normalize_quaternion_xyzw(current.quaternion_xyzw)
    q1 = normalize_quaternion_xyzw(desired.quaternion_xyzw)
    q_rel = quaternion_relative(q0, q1)
    angle = quaternion_angle_rad(q_rel)
    if angle <= max_rotation_step_rad or angle < 1e-12:
        q = q1.copy()
    else:
        q = quaternion_slerp(q0, q1, max_rotation_step_rad / angle)

    return Pose(position=p, quaternion_xyzw=q)
