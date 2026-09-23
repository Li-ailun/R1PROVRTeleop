import unittest

from r1pro_real_bridge.vr_target_bridge import (RealBodyHorizontalGate,
                                                body_gate_diagnostic_text)


class RealBodyHorizontalGateTests(unittest.TestCase):
    def make_gate(self, enabled=True):
        return RealBodyHorizontalGate(
            enabled=enabled,
            window_sec=0.15,
            activation_threshold_m=0.008,
            enter_ratio=1.5,
            hold_ratio=1.2,
            release_threshold_m=0.003,
        )

    @staticmethod
    def raw_position(mapped_x, mapped_y, mapped_z=0.0):
        # Inverse of the existing, unchanged map_vector(v)=(v.z,-v.x,v.y).
        return (-mapped_y, mapped_z, mapped_x)

    def test_disabled_gate_is_exact_original_absolute_mapping(self):
        gate = self.make_gate(enabled=False)
        gate.reset((0.0, 0.0, 0.0))
        position = gate.position(
            anchor=(1.0, 2.0, 3.0),
            vr_anchor=(0.0, 0.0, 0.0),
            current=self.raw_position(0.4, -0.2, 0.1),
            stamp=0.0,
        )
        self.assertEqual(position, (1.4, 1.8, 3.1))

    def test_enabled_gate_emits_only_dominant_forward_axis(self):
        gate = self.make_gate()
        gate.reset((0.0, 0.0, 0.0))
        position = None
        for index in range(1, 9):
            position = gate.position(
                anchor=(1.0, 2.0, 3.0),
                vr_anchor=(0.0, 0.0, 0.0),
                current=self.raw_position(0.003 * index, 0.0005 * index),
                stamp=0.03 * index,
            )
        self.assertGreater(position[0], 1.0)
        self.assertEqual(position[1], 2.0)
        self.assertEqual(position[2], 3.0)

    def test_enabled_gate_preserves_original_vertical_mapping(self):
        gate = self.make_gate()
        gate.reset((0.0, 0.0, 0.0))
        position = gate.position(
            anchor=(1.0, 2.0, 3.0),
            vr_anchor=(0.0, 0.0, 0.0),
            current=self.raw_position(0.0, 0.0, 0.25),
            stamp=0.0,
        )
        self.assertEqual(position, (1.0, 2.0, 3.25))

    def test_reset_discards_previous_session_accumulation(self):
        gate = self.make_gate()
        gate.reset((0.0, 0.0, 0.0))
        for index in range(1, 9):
            position = gate.position(
                anchor=(0.0, 0.0, 0.0),
                vr_anchor=(0.0, 0.0, 0.0),
                current=self.raw_position(0.003 * index, 0.0),
                stamp=0.03 * index,
            )
        self.assertGreater(position[0], 0.0)
        latest = self.raw_position(0.024, 0.0)
        gate.reset(latest)
        position = gate.position(
            anchor=(4.0, 5.0, 6.0),
            vr_anchor=latest,
            current=latest,
            stamp=1.0,
        )
        self.assertEqual(position, (4.0, 5.0, 6.0))

    def test_diagnostic_reports_all_four_actual_gate_directions(self):
        cases = (
            ((+0.012, +0.001), "state=FORWARD_BACK direction=FORWARD"),
            ((-0.012, +0.001), "state=FORWARD_BACK direction=BACKWARD"),
            ((+0.001, +0.012), "state=LEFT_RIGHT direction=LEFT"),
            ((+0.001, -0.012), "state=LEFT_RIGHT direction=RIGHT"),
        )
        for (forward, left), expected in cases:
            gate = self.make_gate()
            gate.gate.update(forward, left, 1.0)
            self.assertIn(expected, body_gate_diagnostic_text(gate.gate))

        forward_gate = self.make_gate()
        forward_gate.gate.update(0.012, 0.001, 1.0)
        self.assertEqual(
            body_gate_diagnostic_text(forward_gate.gate),
            "state=FORWARD_BACK direction=FORWARD "
            "step=(+0.0120,+0.0010) window=(+0.0120,+0.0010) "
            "emitted=(+0.0120,+0.0000)",
        )

    def test_diagnostic_reports_stationary_when_no_axis_passes_gate(self):
        gate = self.make_gate()
        gate.gate.update(0.001, 0.001, 1.0)
        self.assertIn("state=NONE direction=STATIONARY",
                      body_gate_diagnostic_text(gate.gate))


if __name__ == "__main__":
    unittest.main()
