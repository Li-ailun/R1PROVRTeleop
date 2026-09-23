import math
import unittest

from r1pro_real_bridge.monitor import (JointStallMonitor,
                                       base_command_diagnostic_text,
                                       canonical_joint_name,
                                       joint_tracking_snapshot,
                                       summarize_fault_message,
                                       summarize_feedback_status,
                                       summarize_motor_temperature)


class Detail:
    def __init__(self, name, code, descriptions=()):
        self.name = name
        self.error_code = code
        self.error_description = list(descriptions)


class Status:
    def __init__(self, name_id, errors=()):
        self.name_id = name_id
        self.errors = list(errors)


class Temperature:
    def __init__(self, mos=(), winding=()):
        self.most_temps = list(mos)
        self.winding_temps = list(winding)


class MonitorHealthTests(unittest.TestCase):
    def test_base_command_diagnostic_distinguishes_ocs2_from_robot_output(self):
        self.assertEqual(
            base_command_diagnostic_text(
                raw=(0.12, -0.03, 0.20),
                sent=(0.10, 0.00, 0.00),
                motion="MOVING",
                raw_age="0.004s",
                sent_age="0.006s",
            ),
            "[OCS2_BASE] raw=(+0.120,-0.030,+0.200)/0.004s "
            "sent=(+0.100,+0.000,+0.000)/0.006s motion=MOVING",
        )

    def test_canonical_joint_name_matches_official_arm_commands(self):
        self.assertEqual(canonical_joint_name("left_arm_joint3"), "left_joint3")
        self.assertEqual(canonical_joint_name("right_arm_joint7"), "right_joint7")
        self.assertEqual(canonical_joint_name("torso_joint1"), "torso_joint1")

    def test_snapshot_aligns_reordered_joint_names(self):
        result = joint_tracking_snapshot(
            {"left_arm_joint2": 0.1, "left_arm_joint1": 0.4},
            {"left_joint1": 0.2, "left_joint2": 0.05},
            {"left_joint1": 0.01, "left_joint2": 0.02},
            {"left_joint1": 2.0, "left_joint2": 3.0},
        )
        self.assertEqual(result["joint"], "left_joint1")
        self.assertAlmostEqual(result["error_rad"], 0.2)
        self.assertAlmostEqual(result["error_deg"], math.degrees(0.2))
        self.assertAlmostEqual(result["velocity_rad_s"], 0.01)
        self.assertAlmostEqual(result["effort"], 2.0)
        self.assertEqual(result["count"], 2)

    def test_stall_requires_large_error_low_speed_and_duration(self):
        detector = JointStallMonitor(
            error_threshold_deg=5.0, velocity_threshold_rad_s=0.02,
            duration_sec=1.0)
        commands = {"torso_joint1": 0.2}
        measured = {"torso_joint1": 0.0}
        slow = {"torso_joint1": 0.001}

        self.assertIsNone(detector.update(commands, measured, slow, 10.0))
        self.assertIsNone(detector.update(commands, measured, slow, 10.9))
        event = detector.update(commands, measured, slow, 11.01)
        self.assertEqual(event["joint"], "torso_joint1")
        self.assertGreater(event["duration_sec"], 1.0)

    def test_stall_timer_clears_when_joint_moves(self):
        detector = JointStallMonitor(5.0, 0.02, 1.0)
        commands = {"right_joint4": -1.5}
        measured = {"right_joint4": -2.0}
        detector.update(commands, measured, {"right_joint4": 0.0}, 1.0)
        detector.update(commands, measured, {"right_joint4": 0.1}, 1.8)
        self.assertIsNone(
            detector.update(commands, measured, {"right_joint4": 0.0}, 2.2))

    def test_status_and_temperature_summaries_are_compact(self):
        ok = summarize_feedback_status(Status("torso", []))
        zero_entries = summarize_feedback_status(
            Status("torso", [Detail("w1", 0), Detail("w2", 0)]))
        fault = summarize_feedback_status(
            Status("left_arm", [Detail("joint3", 17, ["over current"])]))
        temp = summarize_motor_temperature(Temperature([41, 44], [52, 57]))
        self.assertEqual(ok, "torso:OK")
        self.assertEqual(zero_entries, "torso:OK")
        self.assertIn("joint3:17:over current", fault)
        self.assertEqual(temp, "mos_max=44C winding_max=57C")

    def test_fault_summary_handles_standard_and_structured_messages(self):
        self.assertEqual(summarize_fault_message(type("M", (), {"data": 17})()),
                         "17")
        summary = summarize_fault_message(
            type("M", (), {"code": 3, "description": "over current"})())
        self.assertIn("code=3", summary)
        self.assertIn("description=over current", summary)


if __name__ == "__main__":
    unittest.main()
