#!/usr/bin/env python3

import importlib.util
import unittest
from pathlib import Path


MODULE_PATH = Path(__file__).resolve().parents[1] / "scripts" / "sim_gripper_core.py"
SPEC = importlib.util.spec_from_file_location("sim_gripper_core", MODULE_PATH)
module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(module)


class SimGripperToggleControllerTests(unittest.TestCase):
    def make_controller(self):
        return module.SimGripperToggleController(
            closed_threshold_m=0.025,
            open_threshold_m=0.025,
            closed_target_m=0.0,
            open_target_m=0.05,
            command_rate_hz=30.0,
            command_timeout_sec=3.0,
        )

    def test_closed_feedback_and_rising_edge_request_open(self):
        controller = self.make_controller()
        controller.observe_feedback(0.0)
        self.assertIsNone(controller.update_button(False, mode=0, now=0.0))
        self.assertEqual(controller.update_button(True, mode=0, now=0.1), 0.05)

    def test_open_feedback_and_rising_edge_request_closed(self):
        controller = self.make_controller()
        controller.observe_feedback(0.05)
        controller.update_button(False, mode=0, now=0.0)
        self.assertEqual(controller.update_button(True, mode=0, now=0.1), 0.0)

    def test_held_button_does_not_retrigger(self):
        controller = self.make_controller()
        controller.observe_feedback(0.0)
        controller.update_button(False, mode=0, now=0.0)
        self.assertEqual(controller.update_button(True, mode=0, now=0.1), 0.05)
        self.assertIsNone(controller.update_button(True, mode=0, now=0.2))

    def test_press_outside_mode_zero_is_not_replayed(self):
        controller = self.make_controller()
        controller.observe_feedback(0.0)
        controller.update_button(False, mode=2, now=0.0)
        self.assertIsNone(controller.update_button(True, mode=2, now=0.1))
        self.assertIsNone(controller.update_button(True, mode=0, now=0.2))
        controller.update_button(False, mode=0, now=0.3)
        self.assertEqual(controller.update_button(True, mode=0, now=0.4), 0.05)

    def test_left_and_right_controllers_are_independent(self):
        left = self.make_controller()
        right = self.make_controller()
        left.observe_feedback(0.0)
        right.observe_feedback(0.05)
        left.update_button(False, mode=0, now=0.0)
        right.update_button(False, mode=0, now=0.0)
        self.assertEqual(left.update_button(True, mode=0, now=0.1), 0.05)
        self.assertIsNone(right.update_button(False, mode=0, now=0.1))

    def test_command_repeats_until_feedback_reaches_target(self):
        controller = self.make_controller()
        controller.observe_feedback(0.0)
        controller.update_button(False, mode=0, now=0.0)
        controller.update_button(True, mode=0, now=0.1)
        self.assertEqual(controller.next_command(0.1), 0.05)
        self.assertIsNone(controller.next_command(0.12))
        self.assertEqual(controller.next_command(0.14), 0.05)
        controller.observe_feedback(0.05)
        self.assertIsNone(controller.next_command(0.2))


if __name__ == "__main__":
    unittest.main()
