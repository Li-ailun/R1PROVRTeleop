#!/usr/bin/env python3
import math
import unittest

import numpy as np

from robot_target_math import (
    control_delta_to_torso,
    robot_target_from_control_delta,
)
from vr_mapper_math import Pose, quaternion_to_rotation_matrix


def quat_y(theta):
    return np.array([0.0, math.sin(theta / 2.0), 0.0, math.cos(theta / 2.0)])


class TestRobotTargetMath(unittest.TestCase):
    def test_identity_torso_rotation_preserves_delta(self):
        delta_F = Pose(
            np.array([0.10, -0.02, 0.03]),
            np.array([0.0, 0.0, 0.0, 1.0]),
        )
        delta_T = control_delta_to_torso(delta_F, np.eye(3))
        np.testing.assert_allclose(delta_T.position, delta_F.position, atol=1e-12)
        np.testing.assert_allclose(
            quaternion_to_rotation_matrix(delta_T.quaternion_xyzw),
            np.eye(3),
            atol=1e-12,
        )

    def test_pitched_torso_maps_base_forward_correctly(self):
        # Measured R1 Pro torso pitch is around +34 deg. R_B_T maps torso vectors
        # into base_link. A physical/base +x command must be expressed in torso
        # coordinates as R_B_T^T [dx,0,0].
        theta = math.radians(34.0)
        R_B_T = quaternion_to_rotation_matrix(quat_y(theta))
        delta_F = Pose(
            np.array([0.10, 0.0, 0.0]),
            np.array([0.0, 0.0, 0.0, 1.0]),
        )
        delta_T = control_delta_to_torso(delta_F, R_B_T)

        expected_T = R_B_T.T @ np.array([0.10, 0.0, 0.0])
        np.testing.assert_allclose(delta_T.position, expected_T, atol=1e-12)

        # Transform it back to base_link: it must be exactly +10 cm forward.
        recovered_B = R_B_T @ delta_T.position
        np.testing.assert_allclose(recovered_B, [0.10, 0.0, 0.0], atol=1e-12)

    def test_zero_delta_gives_target_equal_anchor(self):
        theta = math.radians(34.0)
        R_B_T = quaternion_to_rotation_matrix(quat_y(theta))
        anchor = Pose(
            np.array([0.333, 0.252, 0.085]),
            np.array([0.0, -0.773, 0.0, 0.634]),
        )
        delta = Pose.identity()
        target = robot_target_from_control_delta(anchor, delta, R_B_T)
        np.testing.assert_allclose(target.position, anchor.position, atol=1e-12)
        np.testing.assert_allclose(
            quaternion_to_rotation_matrix(target.quaternion_xyzw),
            quaternion_to_rotation_matrix(anchor.quaternion_xyzw),
            atol=1e-12,
        )

    def test_spatial_rotation_is_conjugated_into_torso(self):
        theta = math.radians(34.0)
        R_B_T = quaternion_to_rotation_matrix(quat_y(theta))

        # +20 deg yaw in the semantic control/base frame.
        yaw = math.radians(20.0)
        qz = np.array([0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)])
        delta_F = Pose(np.zeros(3), qz)
        delta_T = control_delta_to_torso(delta_F, R_B_T)

        R_expected = R_B_T.T @ quaternion_to_rotation_matrix(qz) @ R_B_T
        np.testing.assert_allclose(
            quaternion_to_rotation_matrix(delta_T.quaternion_xyzw),
            R_expected,
            atol=1e-12,
        )


if __name__ == "__main__":
    unittest.main()
