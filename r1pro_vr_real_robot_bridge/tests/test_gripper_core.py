import unittest

from r1pro_real_bridge.gripper_core import GripperToggleController


class GripperToggleControllerTests(unittest.TestCase):
    def make_controller(self):
        return GripperToggleController(
            closed_threshold=30.0,
            open_threshold=50.0,
            closed_target=0.0,
            open_target=100.0,
            feedback_timeout_sec=0.25,
            command_rate_hz=30.0,
            command_timeout_sec=3.0,
        )

    def test_rising_edge_opens_a_closed_gripper(self):
        control = self.make_controller()
        control.observe_feedback(10.0, 1.0)
        self.assertIsNone(control.update_button(False, 0, 1.01))
        self.assertEqual(control.update_button(True, 0, 1.02), 100.0)

    def test_rising_edge_closes_an_open_gripper(self):
        control = self.make_controller()
        control.observe_feedback(80.0, 1.0)
        control.update_button(False, 0, 1.01)
        self.assertEqual(control.update_button(True, 0, 1.02), 0.0)

    def test_held_true_and_falling_edge_do_not_retrigger(self):
        control = self.make_controller()
        control.observe_feedback(10.0, 1.0)
        control.update_button(False, 0, 1.01)
        self.assertEqual(control.update_button(True, 0, 1.02), 100.0)
        self.assertIsNone(control.update_button(True, 0, 1.03))
        self.assertIsNone(control.update_button(False, 0, 1.04))

    def test_press_outside_mode0_is_not_replayed_when_mode0_starts(self):
        control = self.make_controller()
        control.observe_feedback(10.0, 1.0)
        self.assertIsNone(control.update_button(True, 2, 1.01))
        self.assertIsNone(control.update_button(True, 0, 1.02))
        control.update_button(False, 0, 1.03)
        self.assertEqual(control.update_button(True, 0, 1.04), 100.0)

    def test_middle_feedback_uses_last_stable_classification(self):
        control = self.make_controller()
        control.observe_feedback(10.0, 1.0)
        control.observe_feedback(40.0, 1.1)
        control.update_button(False, 0, 1.11)
        self.assertEqual(control.update_button(True, 0, 1.12), 100.0)

    def test_middle_feedback_without_stable_history_rejects_toggle(self):
        control = self.make_controller()
        control.observe_feedback(40.0, 1.0)
        control.update_button(False, 0, 1.01)
        self.assertIsNone(control.update_button(True, 0, 1.02))
        self.assertEqual(control.last_rejection, "feedback_state_unknown")

    def test_stale_feedback_rejects_toggle(self):
        control = self.make_controller()
        control.observe_feedback(10.0, 1.0)
        control.update_button(False, 0, 1.1)
        self.assertIsNone(control.update_button(True, 0, 1.3))
        self.assertEqual(control.last_rejection, "feedback_stale")

    def test_command_repeats_at_rate_until_feedback_confirms_target(self):
        control = self.make_controller()
        control.observe_feedback(10.0, 1.0)
        control.update_button(False, 0, 1.01)
        control.update_button(True, 0, 1.02)
        self.assertEqual(control.next_command(1.02), 100.0)
        self.assertIsNone(control.next_command(1.03))
        self.assertEqual(control.next_command(1.06), 100.0)
        control.observe_feedback(60.0, 1.07)
        self.assertIsNone(control.next_command(1.10))
        self.assertIsNone(control.pending_target)

    def test_leaving_mode0_cancels_pending_command(self):
        control = self.make_controller()
        control.observe_feedback(10.0, 1.0)
        control.update_button(False, 0, 1.01)
        control.update_button(True, 0, 1.02)
        control.update_button(True, 2, 1.03)
        self.assertIsNone(control.pending_target)
        self.assertIsNone(control.next_command(1.06))

    def test_command_timeout_stops_republishing(self):
        control = self.make_controller()
        control.observe_feedback(10.0, 1.0)
        control.update_button(False, 0, 1.01)
        control.update_button(True, 0, 1.02)
        self.assertIsNone(control.next_command(4.02))
        self.assertEqual(control.last_rejection, "command_timeout")
        self.assertIsNone(control.pending_target)


if __name__ == "__main__":
    unittest.main()
