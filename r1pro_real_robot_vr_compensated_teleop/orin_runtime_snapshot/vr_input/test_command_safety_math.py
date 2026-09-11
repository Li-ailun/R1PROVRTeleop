#!/usr/bin/env python3

import math
import unittest
import numpy as np

from command_safety_math import (
    clamp_delta_pose,
    pose_distance,
    quaternion_angle_rad,
    quaternion_slerp,
    slew_pose,
)
from vr_mapper_math import Pose, rotation_matrix_to_quaternion_xyzw


def qz(deg: float):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return rotation_matrix_to_quaternion_xyzw(R)


class CommandSafetyMathTest(unittest.TestCase):
    def test_quaternion_angle(self):
        self.assertAlmostEqual(quaternion_angle_rad(qz(30.0)), math.radians(30.0), places=10)

    def test_slerp_halfway(self):
        q = quaternion_slerp([0, 0, 0, 1], qz(20.0), 0.5)
        self.assertAlmostEqual(quaternion_angle_rad(q), math.radians(10.0), places=8)

    def test_clamp_translation_radius(self):
        d = Pose(np.array([0.03, 0.04, 0.0]), qz(0.0))
        c = clamp_delta_pose(d, max_translation_m=0.02, max_rotation_rad=math.radians(5.0))
        self.assertAlmostEqual(np.linalg.norm(c.position), 0.02, places=10)
        np.testing.assert_allclose(c.position / np.linalg.norm(c.position), np.array([0.6, 0.8, 0.0]), atol=1e-10)

    def test_clamp_rotation(self):
        d = Pose(np.zeros(3), qz(20.0))
        c = clamp_delta_pose(d, max_translation_m=0.02, max_rotation_rad=math.radians(5.0))
        self.assertAlmostEqual(quaternion_angle_rad(c.quaternion_xyzw), math.radians(5.0), places=8)

    def test_pose_distance(self):
        a = Pose(np.zeros(3), qz(0.0))
        b = Pose(np.array([0.01, 0.0, 0.0]), qz(12.0))
        dt, dr = pose_distance(a, b)
        self.assertAlmostEqual(dt, 0.01, places=10)
        self.assertAlmostEqual(dr, math.radians(12.0), places=8)

    def test_slew_pose(self):
        a = Pose(np.zeros(3), qz(0.0))
        b = Pose(np.array([0.03, 0.04, 0.0]), qz(20.0))
        c = slew_pose(a, b, max_translation_step_m=0.01, max_rotation_step_rad=math.radians(5.0))
        self.assertAlmostEqual(np.linalg.norm(c.position), 0.01, places=10)
        self.assertAlmostEqual(quaternion_angle_rad(c.quaternion_xyzw), math.radians(5.0), places=8)


if __name__ == "__main__":
    unittest.main()
