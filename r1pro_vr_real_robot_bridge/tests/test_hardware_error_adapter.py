import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from r1pro_real_bridge.command_adapter import RealCommandAdapter
from r1pro_real_bridge.core import HardwareBlockageLatch, SafetyArbiter, VrPoseFreezeGuard


class HardwareErrorAdapterTests(unittest.TestCase):
    def make_adapter(self):
        adapter = RealCommandAdapter.__new__(RealCommandAdapter)
        adapter.hardware_blockage = HardwareBlockageLatch()
        adapter.safety_arbiter = SafetyArbiter()
        adapter.vr_pose_freeze_guard = VrPoseFreezeGuard()
        adapter.safety_history = SimpleNamespace(dump=Mock(return_value="incident.jsonl"))
        adapter.get_logger = Mock(return_value=SimpleNamespace(fatal=Mock()))
        adapter.stop_request_pub = Mock()
        adapter.safety_state_pub = Mock()
        adapter.safety_reason_pub = Mock()
        adapter.operator_pause_pub = Mock()
        adapter.publish_fsm_command = Mock()
        adapter.publish_measured_hold = Mock()
        adapter.ocs2_emergency_stop_pub = Mock()
        adapter.targets_ready = True
        return adapter

    def test_nonzero_error_immediately_dumps_and_holds(self):
        adapter = self.make_adapter()
        message = SimpleNamespace(errors=[SimpleNamespace(
            name="w1", error_code=131072,
            error_description=["BLOCKAGE_PROTECTION"])])
        adapter.hardware_status_cb("torso", message)
        self.assertTrue(adapter.hardware_blockage.latched)
        self.assertTrue(adapter.safety_arbiter.stopped)
        adapter.safety_history.dump.assert_called_once()
        stop_message = adapter.ocs2_emergency_stop_pub.publish.call_args.args[0]
        self.assertTrue(stop_message.data)
        adapter.publish_measured_hold.assert_called_once()

    def test_zero_status_does_not_hold(self):
        adapter = self.make_adapter()
        message = SimpleNamespace(errors=[SimpleNamespace(
            name="w1", error_code=0, error_description=[])])
        adapter.hardware_status_cb("torso", message)
        self.assertFalse(adapter.hardware_blockage.latched)
        self.assertFalse(adapter.safety_arbiter.stopped)
        adapter.ocs2_emergency_stop_pub.publish.assert_not_called()

    def test_latched_error_does_not_redump_on_following_frames(self):
        adapter = self.make_adapter()
        message = SimpleNamespace(errors=[SimpleNamespace(
            name="w1", error_code=4, error_description=["OTHER"])])
        adapter.hardware_status_cb("torso", message)
        adapter.hardware_status_cb("torso", message)
        adapter.safety_history.dump.assert_called_once()
        adapter.ocs2_emergency_stop_pub.publish.assert_called_once()


if __name__ == "__main__":
    unittest.main()
