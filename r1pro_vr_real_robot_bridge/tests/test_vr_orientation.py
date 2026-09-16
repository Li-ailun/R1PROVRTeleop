import math
import unittest

from r1pro_real_bridge.vr_target_bridge import RealVrTargetBridge, vr_math


class VrOrientationMappingTests(unittest.TestCase):
    def test_only_controller_twist_keeps_positive_rotation_for_both_hands(self):
        bridge = object.__new__(RealVrTargetBridge)
        identity_pose = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        bridge.vr_anchor = {
            "left": ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
            "right": ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        }
        bridge.target_anchor = {"left": identity_pose, "right": identity_pose}
        angle = math.radians(20.0)
        half_sine = math.sin(angle / 2.0)
        half_cosine = math.cos(angle / 2.0)
        # The Quest controller longitudinal/twist axis is local Z. Empirical
        # robot convention keeps Z rotation positive, while local X/Y retain
        # the inverse convention already validated for tilt and pitch.
        cases = (
            ((half_sine, 0.0, 0.0, half_cosine), -1.0, "local X tilt"),
            ((0.0, half_sine, 0.0, half_cosine), -1.0, "local Y pitch"),
            ((0.0, 0.0, half_sine, half_cosine), +1.0, "local Z twist"),
        )

        for current_q, direction, label in cases:
            expected_q = tuple(direction * value for value in current_q[:3]) + (current_q[3],)
            expected = vr_math.mat_mul(
                vr_math.mat_mul(vr_math.C, vr_math.quat_matrix(expected_q)),
                vr_math.transpose(vr_math.C),
            )
            for side in ("left", "right"):
                mapped = bridge.mapped_pose(side, ((0.0, 0.0, 0.0), current_q))
                actual = vr_math.quat_matrix(mapped[3:])
                for row in range(3):
                    for column in range(3):
                        self.assertAlmostEqual(
                            actual[row][column], expected[row][column], places=9,
                            msg=(f"{side} {label} direction differs at "
                                 f"[{row},{column}]"),
                        )


if __name__ == "__main__":
    unittest.main()
