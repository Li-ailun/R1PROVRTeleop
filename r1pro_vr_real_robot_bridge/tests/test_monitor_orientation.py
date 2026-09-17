import math
import unittest

from r1pro_real_bridge.monitor import body_orientation_diagnostics, wrap_degrees


def quaternion_about_z(degrees):
    half = math.radians(degrees) / 2.0
    return (0.0, 0.0, math.sin(half), math.cos(half))


class MonitorOrientationTests(unittest.TestCase):
    def test_wrap_degrees_uses_shortest_signed_difference(self):
        self.assertAlmostEqual(wrap_degrees(181.0), -179.0)
        self.assertAlmostEqual(wrap_degrees(-181.0), 179.0)

    def test_body_diagnostics_separates_world_tracking_from_base_compensation(self):
        diagnostics = body_orientation_diagnostics(
            quaternion_about_z(20.0),
            quaternion_about_z(12.0),
            quaternion_about_z(10.0),
        )

        self.assertAlmostEqual(diagnostics["target_yaw_deg"], 12.0, places=6)
        self.assertAlmostEqual(diagnostics["link4_yaw_deg"], 10.0, places=6)
        self.assertAlmostEqual(diagnostics["base_yaw_deg"], 20.0, places=6)
        self.assertAlmostEqual(diagnostics["link4_relative_base_yaw_deg"], -10.0, places=6)
        self.assertAlmostEqual(diagnostics["target_link4_yaw_error_deg"], 2.0, places=6)

    def test_body_diagnostics_reports_roll_and_pitch_without_changing_yaw(self):
        half = math.radians(15.0) / 2.0
        target_roll = (math.sin(half), 0.0, 0.0, math.cos(half))
        diagnostics = body_orientation_diagnostics(
            quaternion_about_z(0.0), target_roll, quaternion_about_z(0.0))

        self.assertAlmostEqual(diagnostics["target_roll_deg"], 15.0, places=6)
        self.assertAlmostEqual(diagnostics["target_pitch_deg"], 0.0, places=6)
        self.assertAlmostEqual(diagnostics["target_yaw_deg"], 0.0, places=6)


if __name__ == "__main__":
    unittest.main()
