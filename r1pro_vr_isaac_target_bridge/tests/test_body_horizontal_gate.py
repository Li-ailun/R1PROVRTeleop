#!/usr/bin/env python3

import importlib.util
import math
import unittest
from pathlib import Path


MODULE_PATH = (
    Path(__file__).resolve().parents[1]
    / "scripts"
    / "vr_pose_to_isaac_targets.py"
)
SPEC = importlib.util.spec_from_file_location("vr_targets", MODULE_PATH)
vr_targets = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(vr_targets)


class BodyHorizontalGateTest(unittest.TestCase):
    def make_gate(self):
        return vr_targets.BodyHorizontalGate(
            window_sec=0.15,
            activation_threshold_m=0.008,
            enter_ratio=1.5,
            hold_ratio=1.2,
            release_threshold_m=0.003,
        )

    def test_current_mapped_axes_are_not_heading_corrected(self):
        forward, left = vr_targets.BodyHorizontalGate._project(0.003, -0.001)
        self.assertAlmostEqual(forward, 0.003, places=8)
        self.assertAlmostEqual(left, -0.001, places=8)

    def test_gate_disabled_uses_original_absolute_body_mapping(self):
        position = vr_targets.body_target_position(
            anchor=(1.0, 2.0, 3.0),
            mapped_delta=(0.4, -0.2, 0.1),
            scale=0.5,
            gate_output=(99.0, 99.0),
            gate_enabled=False,
        )
        self.assertEqual(position, (1.2, 1.9, 3.05))

    def test_gate_enabled_uses_filtered_horizontal_and_original_vertical(self):
        position = vr_targets.body_target_position(
            anchor=(1.0, 2.0, 3.0),
            mapped_delta=(0.4, -0.2, 0.1),
            scale=0.5,
            gate_output=(0.03, -0.01),
            gate_enabled=True,
        )
        self.assertEqual(position, (1.015, 1.995, 3.05))

    def test_boolean_environment_value_accepts_only_explicit_true_false(self):
        self.assertTrue(vr_targets.parse_bool("true"))
        self.assertFalse(vr_targets.parse_bool("false"))
        with self.assertRaises(ValueError):
            vr_targets.parse_bool("maybe")

    @staticmethod
    def mapped_from_operator(forward, left):
        # Inverse of the orthonormal operator-frame projection calibrated
        # from hmd_motion_20260918_114215.csv.
        fx, fy = vr_targets.BODY_FORWARD_BASIS
        lx, ly = vr_targets.BODY_LEFT_BASIS
        return (forward * fx + left * lx, forward * fy + left * ly)

    def feed(self, gate, forward, left, start=0.0, count=8, dt=0.03):
        result = (0.0, 0.0)
        dx, dy = self.mapped_from_operator(forward, left)
        for index in range(count):
            result = gate.update(dx, dy, start + index * dt)
        return result

    def test_forward_motion_is_projected_to_positive_x_only(self):
        gate = self.make_gate()
        out_x, out_y = self.feed(gate, 0.003, 0.0002)
        self.assertAlmostEqual(out_x, 0.003, places=8)
        self.assertEqual(out_y, 0.0)

    def test_left_motion_is_projected_to_positive_y_only(self):
        gate = self.make_gate()
        out_x, out_y = self.feed(gate, 0.0002, 0.003)
        self.assertEqual(out_x, 0.0)
        self.assertAlmostEqual(out_y, 0.003, places=8)

    def test_ambiguous_diagonal_motion_is_discarded(self):
        gate = self.make_gate()
        self.assertEqual(self.feed(gate, 0.003, 0.003), (0.0, 0.0))

    def test_subthreshold_motion_is_discarded(self):
        gate = self.make_gate()
        self.assertEqual(self.feed(gate, 0.0005, 0.0), (0.0, 0.0))

    def test_rejected_motion_is_never_replayed_after_axis_becomes_clear(self):
        gate = self.make_gate()
        self.feed(gate, 0.003, 0.003, count=7)
        self.assertEqual((gate.output_x, gate.output_y), (0.0, 0.0))
        emitted_x = 0.0
        out_y = 0.0
        dx, dy = self.mapped_from_operator(0.003, 0.0)
        for index in range(8):
            out_x, out_y = gate.update(dx, dy, 0.21 + index * 0.03)
            emitted_x += out_x
        self.assertAlmostEqual(out_x, 0.003, places=8)
        self.assertEqual(out_y, 0.0)
        self.assertAlmostEqual(gate.output_x, emitted_x, places=8)
        self.assertEqual(gate.output_y, 0.0)

    def test_reset_clears_window_state_and_accumulated_output(self):
        gate = self.make_gate()
        self.feed(gate, 0.003, 0.0)
        self.assertGreater(gate.output_x, 0.0)
        gate.reset()
        self.assertEqual(gate.state, vr_targets.BodyHorizontalGate.NONE)
        self.assertEqual((gate.output_x, gate.output_y), (0.0, 0.0))
        self.assertEqual(gate.update(0.003, 0.0, 1.0), (0.0, 0.0))

    def test_vertical_and_orientation_math_are_not_part_of_gate(self):
        gate = self.make_gate()
        self.assertEqual(len(gate.update(0.0, 0.0, 0.0)), 2)

    def test_exposes_projected_increment_and_window_for_live_diagnostics(self):
        gate = self.make_gate()
        dx, dy = self.mapped_from_operator(0.003, -0.001)
        gate.update(dx, dy, 0.0)
        self.assertAlmostEqual(gate.last_forward, 0.003, places=8)
        self.assertAlmostEqual(gate.last_left, -0.001, places=8)
        self.assertAlmostEqual(gate.window_forward, 0.003, places=8)
        self.assertAlmostEqual(gate.window_left, -0.001, places=8)


if __name__ == "__main__":
    unittest.main()
