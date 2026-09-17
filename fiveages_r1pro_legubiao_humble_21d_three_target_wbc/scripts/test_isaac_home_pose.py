#!/usr/bin/env python3

import math
import unittest

from isaac_home_pose import HOME_BY_JOINT, home_degrees


class IsaacHomePoseTest(unittest.TestCase):
    def test_fixed_home_contains_all_18_upper_body_joints(self):
        self.assertEqual(len(HOME_BY_JOINT), 18)
        self.assertEqual(HOME_BY_JOINT["left_joint4"], -2.018)
        self.assertEqual(HOME_BY_JOINT["right_joint4"], -2.018)

    def test_left_and_right_arm_reset_are_mirrored_by_name_and_equal_by_value(self):
        for index in range(1, 8):
            self.assertEqual(
                HOME_BY_JOINT[f"left_joint{index}"],
                HOME_BY_JOINT[f"right_joint{index}"],
            )

    def test_usd_angular_drive_targets_are_degrees(self):
        targets = home_degrees()
        self.assertAlmostEqual(targets["left_joint4"], math.degrees(-2.018))
        self.assertAlmostEqual(targets["right_joint4"], math.degrees(-2.018))


if __name__ == "__main__":
    unittest.main()
