import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from r1pro_real_bridge.command_adapter import RealCommandAdapter
from r1pro_real_bridge.core import SafetyArbiter


class SafetyArbiterAdapterTests(unittest.TestCase):
    def make_adapter(self):
        adapter = RealCommandAdapter.__new__(RealCommandAdapter)
        adapter.safety_arbiter = SafetyArbiter()
        adapter.pause_request_pub = Mock()
        adapter.stop_request_pub = Mock()
        adapter.safety_state_pub = Mock()
        adapter.safety_reason_pub = Mock()
        adapter.operator_pause_pub = Mock()
        adapter.ocs2_emergency_stop_pub = Mock()
        adapter.publish_fsm_command = Mock()
        adapter.publish_measured_hold = Mock()
        adapter.get_logger = Mock(return_value=SimpleNamespace(
            info=Mock(), warning=Mock(), error=Mock(), fatal=Mock()))
        adapter.targets_ready = True
        adapter.vr_pose_freeze_guard = Mock()
        adapter.ocs_rearm = Mock()
        return adapter

    def test_pause_and_resume_use_unified_arbiter(self):
        adapter = self.make_adapter()
        adapter.safety_arbiter.mark_running()
        adapter.request_safety_pause("left_disconnect", 1.0)
        self.assertEqual(adapter.safety_arbiter.state, "PAUSED")
        self.assertEqual(
            adapter.pause_request_pub.publish.call_args.args[0].data,
            "PAUSE:left_disconnect")
        adapter.publish_measured_hold.assert_called_once_with(
            1.0, "paused:left_disconnect")
        adapter.request_safety_resume("left_disconnect", 2.0)
        self.assertEqual(adapter.safety_arbiter.state, "REARMING")
        self.assertEqual(
            adapter.pause_request_pub.publish.call_args.args[0].data,
            "RESUME:left_disconnect")
        adapter.ocs_rearm.begin.assert_called_once()

    def test_stop_side_effects_happen_only_once_and_reason_is_immutable(self):
        adapter = self.make_adapter()
        adapter.safety_arbiter.mark_running()
        adapter.request_safety_stop("joint_step:left_joint1", 1.0)
        adapter.request_safety_stop("hardware_error:torso:w1", 2.0)
        self.assertEqual(adapter.safety_arbiter.state, "STOPPED_LATCHED")
        self.assertEqual(adapter.safety_arbiter.reason,
                         "joint_step:left_joint1")
        self.assertEqual(adapter.ocs2_emergency_stop_pub.publish.call_count, 1)
        adapter.publish_measured_hold.assert_called_once_with(
            1.0, "joint_step:left_joint1")
        self.assertEqual(adapter.stop_request_pub.publish.call_count, 2)
        adapter.publish_fsm_command.assert_called_once_with(2, 1.0, force=True)

    def test_stop_cannot_be_resumed(self):
        adapter = self.make_adapter()
        adapter.request_safety_stop("vr_pose_frozen:head", 1.0)
        adapter.request_safety_resume("left_disconnect", 2.0)
        self.assertEqual(adapter.safety_arbiter.state, "STOPPED_LATCHED")
        adapter.ocs_rearm.begin.assert_not_called()

    def test_joint_step_violation_is_a_restart_only_stop(self):
        adapter = self.make_adapter()
        adapter.safety_arbiter.mark_running()
        violation = SimpleNamespace(
            joint_name="right_joint4", previous=-2.018, current=-1.80,
            delta_deg=12.49, threshold_deg=8.0)
        adapter.handle_joint_step_violation(violation, 3.0)
        self.assertEqual(adapter.safety_arbiter.state, "STOPPED_LATCHED")
        self.assertEqual(adapter.safety_arbiter.reason,
                         "joint_step:right_joint4:12.490deg")
        self.assertEqual(adapter.ocs2_emergency_stop_pub.publish.call_count, 1)

    def test_topic_callbacks_do_not_republish_the_same_request(self):
        adapter = self.make_adapter()
        adapter.pause_request_cb(SimpleNamespace(data="PAUSE:left_disconnect"))
        self.assertEqual(adapter.pause_request_pub.publish.call_count, 0)
        adapter.stop_request_cb(SimpleNamespace(data="external_fault"))
        self.assertEqual(adapter.stop_request_pub.publish.call_count, 0)
        self.assertEqual(adapter.ocs2_emergency_stop_pub.publish.call_count, 1)

    def test_invalid_external_pause_request_is_rejected(self):
        adapter = self.make_adapter()
        adapter.pause_request_cb(SimpleNamespace(data="PAUSE:unknown"))
        self.assertEqual(adapter.safety_arbiter.state, "STARTING")

    def test_action_mismatched_pause_sources_are_rejected_without_exception(self):
        adapter = self.make_adapter()
        adapter.pause_request_cb(SimpleNamespace(data="PAUSE:vr_mode_0"))
        adapter.pause_request_cb(SimpleNamespace(data="RESUME:vr_mode_2"))
        self.assertEqual(adapter.safety_arbiter.state, "STARTING")
        adapter.publish_fsm_command.assert_not_called()

    def test_explicit_rearm_releases_target_pause_after_reset(self):
        adapter = self.make_adapter()
        adapter.safety_arbiter.begin_reset()
        adapter.begin_safety_rearm(4.0)
        self.assertEqual(adapter.safety_arbiter.state, "REARMING")
        pause_message = adapter.operator_pause_pub.publish.call_args.args[0]
        self.assertFalse(pause_message.data)
        adapter.ocs_rearm.begin.assert_called_once()


if __name__ == "__main__":
    unittest.main()
