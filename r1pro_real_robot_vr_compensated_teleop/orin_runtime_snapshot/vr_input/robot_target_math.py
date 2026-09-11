#!/usr/bin/env python3
"""Pure math for mapping VR control-frame deltas into RelaxedIK torso frame.

No ROS publishers and no robot commands live here.

Conventions:
- F: frozen VR semantic control frame (+x forward, +y left, +z up)
- B: robot base_link semantic frame (+x forward, +y left, +z up)
- T: torso_link4, which is the RelaxedIK base frame
- E: left/right_gripper_link, which is the RelaxedIK EE frame

For Phase-2 debug, F coordinates are interpreted directly as B semantic axes.
Because torso_link4 can be pitched relative to base_link, a control delta must be
rotated into T before being added to the torso-relative EE anchor.
"""

from __future__ import annotations

import numpy as np

from vr_mapper_math import (
    Pose,
    apply_spatial_delta,
    quaternion_to_rotation_matrix,
    rotation_matrix_to_quaternion_xyzw,
)


def _validate_rotation(R, name: str) -> np.ndarray:
    R = np.asarray(R, dtype=np.float64).reshape(3, 3)
    if not np.all(np.isfinite(R)):
        raise ValueError(f"{name} contains non-finite values")
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-8):
        raise ValueError(f"{name} must be orthonormal")
    if np.linalg.det(R) < 0.999999:
        raise ValueError(f"{name} must be right-handed")
    return R


def control_delta_to_torso(delta_F: Pose, R_B_T) -> Pose:
    """Express a spatial delta from semantic base/control axes in torso_link4.

    ``R_B_T`` maps vectors T -> B, i.e. it is the rotation part of
    ``base_link -> torso_link4``.

    F is semantically aligned with B for Phase-2, so:

        dp_T = R_T_B dp_F = R_B_T^T dp_F
        dR_T = R_T_B dR_F R_B_T

    This is essential when torso_link4 is pitched: naively adding +x directly
    in torso coordinates would move along tilted torso +x rather than physical
    robot-forward.
    """
    R_B_T = _validate_rotation(R_B_T, "R_B_T")
    R_T_B = R_B_T.T

    dp_F = np.asarray(delta_F.position, dtype=np.float64).reshape(3)
    dR_F = quaternion_to_rotation_matrix(delta_F.quaternion_xyzw)

    dp_T = R_T_B @ dp_F
    dR_T = R_T_B @ dR_F @ R_B_T

    return Pose(dp_T, rotation_matrix_to_quaternion_xyzw(dR_T))


def robot_target_from_control_delta(
    ee_anchor_T: Pose,
    delta_F: Pose,
    R_B_T,
) -> Pose:
    """Apply the VR spatial delta to an EE anchor represented in torso_link4."""
    delta_T = control_delta_to_torso(delta_F, R_B_T)
    return apply_spatial_delta(ee_anchor_T, delta_T)
