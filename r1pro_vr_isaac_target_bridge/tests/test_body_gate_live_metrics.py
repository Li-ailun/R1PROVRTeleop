#!/usr/bin/env python3

import importlib.util
import unittest
from pathlib import Path


MODULE_PATH = (
    Path(__file__).resolve().parents[1]
    / "scripts"
    / "test_body_horizontal_gate_live.py"
)
SPEC = importlib.util.spec_from_file_location("gate_live", MODULE_PATH)
gate_live = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(gate_live)


class PhaseMetricsTest(unittest.TestCase):
    def test_phase_rejects_nonzero_control_mode(self):
        with self.assertRaisesRegex(RuntimeError, "control_mode=0"):
            gate_live.require_control_mode_zero(2)

    def test_phase_accepts_mode_zero(self):
        gate_live.require_control_mode_zero(0)

    def test_forward_phase_counts_correct_wrong_and_none(self):
        metrics = gate_live.PhaseMetrics("forward")
        metrics.observe(0.00, "NONE", 0.0, 0.0)
        metrics.observe(0.10, "FORWARD_BACK", 0.002, 0.0)
        metrics.observe(0.20, "LEFT_RIGHT", 0.0, 0.002)

        self.assertEqual(metrics.total, 3)
        self.assertEqual(metrics.correct_axis, 1)
        self.assertEqual(metrics.wrong_axis, 1)
        self.assertEqual(metrics.none, 1)
        self.assertEqual(metrics.correct_sign, 1)
        self.assertAlmostEqual(metrics.activation_latency_sec, 0.10)

    def test_backward_requires_negative_forward_output(self):
        metrics = gate_live.PhaseMetrics("backward")
        metrics.observe(0.00, "FORWARD_BACK", 0.002, 0.0)
        metrics.observe(0.03, "FORWARD_BACK", -0.002, 0.0)
        self.assertEqual(metrics.correct_axis, 2)
        self.assertEqual(metrics.correct_sign, 1)

    def test_stationary_treats_any_active_axis_as_false_activation(self):
        metrics = gate_live.PhaseMetrics("stationary")
        metrics.observe(0.00, "NONE", 0.0, 0.0)
        metrics.observe(0.03, "LEFT_RIGHT", 0.0, 0.001)
        self.assertEqual(metrics.correct_axis, 1)
        self.assertEqual(metrics.wrong_axis, 1)
        self.assertEqual(metrics.none, 1)

    def test_left_and_right_signs(self):
        left = gate_live.PhaseMetrics("left")
        right = gate_live.PhaseMetrics("right")
        left.observe(0.0, "LEFT_RIGHT", 0.0, 0.001)
        right.observe(0.0, "LEFT_RIGHT", 0.0, -0.001)
        self.assertEqual(left.correct_sign, 1)
        self.assertEqual(right.correct_sign, 1)


if __name__ == "__main__":
    unittest.main()
