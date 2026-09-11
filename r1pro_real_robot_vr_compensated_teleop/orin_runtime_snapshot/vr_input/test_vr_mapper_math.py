#!/usr/bin/env python3
import math
import unittest

import numpy as np

from vr_mapper_math import (
    Pose,
    R1ProVRMapperCore,
    compose_pose,
    control_frame_rotation_from_hmd_pose,
    pose_is_valid,
    quest_raw_pose_to_ros_like,
    quest_raw_quaternion_to_ros_like_fast,
    quaternion_to_rotation_matrix,
    relative_pose,
    spatial_relative_pose,
    spatial_relative_pose_in_frame,
    apply_spatial_delta,
)


class TestQuestConversion(unittest.TestCase):
    def test_position_axes(self):
        p = quest_raw_pose_to_ros_like(
            [1.0, 2.0, 3.0],
            [0.0, 0.0, 0.0, 1.0],
        )
        np.testing.assert_allclose(p.position, [1.0, 3.0, 2.0], atol=1e-12)

    def test_identity_quaternion(self):
        p = quest_raw_pose_to_ros_like(
            [1.0, 2.0, 3.0],
            [0.0, 0.0, 0.0, 1.0],
        )
        np.testing.assert_allclose(
            p.quaternion_xyzw,
            [0.0, 0.0, 0.0, 1.0],
            atol=1e-12,
        )

    def test_fast_quaternion_matches_matrix_conversion(self):
        samples = [
            [0.1, 0.2, 0.3, 0.9],
            [-0.3, 0.1, 0.2, 0.9],
            [0.4, -0.2, 0.1, 0.8],
        ]
        for q in samples:
            via_matrix = quest_raw_pose_to_ros_like([1, 1, 1], q).quaternion_xyzw
            via_fast = quest_raw_quaternion_to_ros_like_fast(q)

            # q and -q are equivalent.
            same = min(
                np.linalg.norm(via_matrix - via_fast),
                np.linalg.norm(via_matrix + via_fast),
            )
            self.assertLess(same, 1e-10)

    def test_zero_position_is_invalid(self):
        self.assertFalse(
            pose_is_valid(
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            )
        )

    def test_normal_controller_pose_is_valid(self):
        self.assertTrue(
            pose_is_valid(
                [-0.2, 1.2, 0.3],
                [0.1, 0.2, 0.3, 0.9],
            )
        )




class TestFrozenHMDControlFrame(unittest.TestCase):
    def test_identity_hmd_uses_local_plus_y_as_forward(self):
        # With identity HMD orientation, local +Y is world +Y. Therefore the
        # frozen control frame is x_F=+Y_W, y_F=-X_W, z_F=+Z_W.
        hmd = Pose.identity()
        R_WF = control_frame_rotation_from_hmd_pose(hmd)
        np.testing.assert_allclose(R_WF[:, 0], [0.0, 1.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(R_WF[:, 1], [-1.0, 0.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(R_WF[:, 2], [0.0, 0.0, 1.0], atol=1e-12)
        self.assertAlmostEqual(float(np.linalg.det(R_WF)), 1.0, places=12)

    def test_measured_hmd_sample_builds_expected_forward(self):
        # Raw Quest sample measured while facing the calibrated physical-forward
        # direction. The expected internal HMD +Y horizontal direction is about
        # [0.309, 0.951, 0].
        hmd = quest_raw_pose_to_ros_like(
            [-0.12865638732910156, 1.434354543685913, 0.05163583159446716],
            [
                0.011059446260333061,
                -0.15634529292583466,
                -0.000685475068166852,
                -0.987640380859375,
            ],
        )
        R_WF = control_frame_rotation_from_hmd_pose(hmd)
        np.testing.assert_allclose(
            R_WF[:, 0], [0.3088858, 0.9510991, 0.0], atol=2e-5
        )
        np.testing.assert_allclose(R_WF[:, 2], [0.0, 0.0, 1.0], atol=1e-12)

    def test_world_forward_maps_to_control_plus_x(self):
        hmd = Pose.identity()
        R_WF = control_frame_rotation_from_hmd_pose(hmd)
        anchor = Pose.identity()
        current = Pose(
            position=np.array([0.0, 0.25, 0.0]),
            quaternion_xyzw=np.array([0.0, 0.0, 0.0, 1.0]),
        )
        delta = spatial_relative_pose_in_frame(anchor, current, R_WF)
        np.testing.assert_allclose(delta.position, [0.25, 0.0, 0.0], atol=1e-12)

    def test_control_frame_is_frozen_inside_core(self):
        # Freeze F such that +Y_W is forward. Subsequent controller motion is
        # interpreted with that same frame; no later HMD input exists in core.
        R_WF = control_frame_rotation_from_hmd_pose(Pose.identity())
        core = R1ProVRMapperCore()
        left = Pose.identity()
        right = Pose.identity()
        core.activate(left, right, control_frame_R_world=R_WF)

        moved_left = Pose(
            position=np.array([0.0, 0.10, 0.0]),
            quaternion_xyzw=np.array([0.0, 0.0, 0.0, 1.0]),
        )
        ld, _, _, _ = core.update(moved_left, right)
        np.testing.assert_allclose(ld.position, [0.10, 0.0, 0.0], atol=1e-12)


class TestRelativeSE3(unittest.TestCase):
    def test_identity_anchor_translation(self):
        a = Pose.identity()
        b = Pose(
            position=np.array([0.1, -0.2, 0.3]),
            quaternion_xyzw=np.array([0.0, 0.0, 0.0, 1.0]),
        )
        d = relative_pose(a, b)
        np.testing.assert_allclose(d.position, b.position, atol=1e-12)


    def test_spatial_translation_ignores_anchor_orientation(self):
        # Anchor rotated +90 deg about world Z. A +X world translation must still
        # report +X, rather than being rotated into the controller body frame.
        half = math.sqrt(0.5)
        anchor = Pose(
            position=np.array([1.0, 2.0, 3.0]),
            quaternion_xyzw=np.array([0.0, 0.0, half, half]),
        )
        current = Pose(
            position=np.array([1.2, 2.0, 3.0]),
            quaternion_xyzw=np.array([0.0, 0.0, half, half]),
        )
        d = spatial_relative_pose(anchor, current)
        np.testing.assert_allclose(d.position, [0.2, 0.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(
            d.quaternion_xyzw, [0.0, 0.0, 0.0, 1.0], atol=1e-12
        )

    def test_spatial_rotation_is_world_expressed(self):
        # R_current = R_delta * R_anchor, so spatial delta should recover R_delta.
        half = math.sqrt(0.5)
        anchor = Pose(
            position=np.zeros(3),
            quaternion_xyzw=np.array([half, 0.0, 0.0, half]),
        )
        delta = Pose(
            position=np.zeros(3),
            quaternion_xyzw=np.array([0.0, 0.0, half, half]),
        )
        current = apply_spatial_delta(anchor, delta)
        recovered = spatial_relative_pose(anchor, current)

        R_expected = quaternion_to_rotation_matrix(delta.quaternion_xyzw)
        R_recovered = quaternion_to_rotation_matrix(recovered.quaternion_xyzw)
        np.testing.assert_allclose(R_recovered, R_expected, atol=1e-12)

    def test_reanchor_zero_motion(self):
        core = R1ProVRMapperCore()
        left = Pose(
            np.array([0.2, 0.3, 0.4]),
            np.array([0.0, 0.0, 0.0, 1.0]),
        )
        right = Pose(
            np.array([0.2, -0.3, 0.4]),
            np.array([0.0, 0.0, 0.0, 1.0]),
        )
        core.activate(left, right)

        ld, rd, lt, rt = core.update(left, right)

        np.testing.assert_allclose(ld.position, [0, 0, 0], atol=1e-12)
        np.testing.assert_allclose(rd.position, [0, 0, 0], atol=1e-12)
        np.testing.assert_allclose(
            ld.quaternion_xyzw,
            [0, 0, 0, 1],
            atol=1e-12,
        )

    def test_hold_drops_anchor(self):
        core = R1ProVRMapperCore()
        p = Pose.identity()
        core.activate(p, p)
        core.hold("test")
        self.assertIsNone(core.left_controller_anchor)
        self.assertIsNone(core.right_controller_anchor)


if __name__ == "__main__":
    unittest.main()
