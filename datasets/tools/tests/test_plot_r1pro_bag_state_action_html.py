#!/usr/bin/env python3

import importlib.util
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "plot_r1pro_bag_state_action_html.py"
SPEC = importlib.util.spec_from_file_location("bag_state_action_html", SCRIPT)
module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(module)


class FakeJointState:
    def __init__(self, name, position):
        self.name = name
        self.position = position
        self.velocity = [99.0] * len(position)
        self.effort = [88.0] * len(position)


class StateActionHtmlTests(unittest.TestCase):
    def test_position_array_is_expanded_even_when_name_has_one_group_label(self):
        message = FakeJointState(["left_arm"], list(range(7)))
        self.assertEqual(
            module.extract_positions(message, expected_dim=7),
            [float(value) for value in range(7)],
        )

    def test_wrong_position_dimension_is_rejected(self):
        message = FakeJointState(["torso"], [0.0, 1.0, 2.0])
        with self.assertRaisesRegex(ValueError, "expected 4 position values"):
            module.extract_positions(message, expected_dim=4)

    def test_display_decimation_keeps_first_and_last_samples(self):
        times = [float(i) for i in range(100)]
        values = [float(i * 2) for i in range(100)]
        out_t, out_v = module.decimate_series(times, values, max_points=10)
        self.assertLessEqual(len(out_t), 10)
        self.assertEqual((out_t[0], out_v[0]), (0.0, 0.0))
        self.assertEqual((out_t[-1], out_v[-1]), (99.0, 198.0))

    def test_html_contains_interactive_state_action_controls(self):
        payload = {
            "bag": "example",
            "duration_sec": 1.0,
            "groups": {
                "torso": {
                    "title": "Torso",
                    "state": [{"name": "torso_joint1", "t": [0.0], "v": [0.1]}],
                    "action": [{"name": "torso_joint1", "t": [0.0], "v": [0.2]}],
                }
            },
        }
        html = module.build_html(payload)
        self.assertIn("State + Action", html)
        self.assertIn("statePlot", html)
        self.assertIn("actionPlot", html)
        self.assertIn("overlayPlot", html)
        self.assertIn("Plotly.react", html)
        self.assertNotIn('"velocity"', html)
        self.assertNotIn('"effort"', html)


if __name__ == "__main__":
    unittest.main()
