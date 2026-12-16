"""Exercise both adapter modes without initializing ROS or contacting hardware."""
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from hdas_msg.msg import FeedbackStatus, FeedbackStatusDetail
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, String

from r1pro_real_bridge.command_adapter import RealCommandAdapter
from r1pro_real_bridge.core import MODEL_JOINT_NAMES, FreshnessPolicy, evaluate_gate
from r1pro_real_bridge.monitor import Monitor
from r1pro_real_bridge.state_adapter import RealStateAdapter


@pytest.fixture
def make_node(monkeypatch):
    def make(cls, **params):
        subscriptions, publishers = {}, {}
        monkeypatch.setattr(Node, "__init__", lambda *args: None)
        monkeypatch.setattr(Node, "declare_parameter", lambda _, k, v: params.setdefault(k, v))
        monkeypatch.setattr(Node, "get_parameter", lambda _, k: SimpleNamespace(value=params[k]))
        monkeypatch.setattr(Node, "get_logger", lambda _: Mock())
        monkeypatch.setattr(Node, "get_clock", lambda _: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)))
        monkeypatch.setattr(Node, "create_publisher", lambda _, typ, name, qos: publishers.setdefault(name, Mock()))
        monkeypatch.setattr(Node, "create_subscription",
                            lambda _, typ, name, callback, qos: subscriptions.setdefault(name, callback))
        monkeypatch.setattr(Node, "create_timer", lambda *args: None)
        node = cls()
        node.safety_history = Mock()
        return node, subscriptions, publishers
    return make


def test_only_mobile_requires_odom_and_cmd_vel():
    measured = dict(torso=10., left=10., right=10.)
    command = dict(joints=10.)
    mobile, fixed = FreshnessPolicy(), FreshnessPolicy(fixed_base=True)
    def gate(policy):
        return evaluate_gate(10.1, measured, command, 3, True, policy).reason
    assert gate(fixed) == "ready" and gate(mobile) == "stale_state:odom"
    measured["odom"] = 10.
    assert gate(mobile) == "stale_command:base"
    command["base"] = 10.
    assert gate(mobile) == "ready"
    del measured["left"]
    assert gate(fixed) == "stale_state:left"
    measured["left"] = 10.
    command["joints"] = 9.
    assert gate(fixed) == "stale_command:joints"


def test_fixed_state_no_synthetic_odom(make_node):
    node, sub, pub = make_node(RealStateAdapter, fixed_base=True)
    assert "/localization/odom_results" not in sub and "/r1pro/real/odom" not in pub
    for group, count in (("torso",4), ("arm_left",7), ("arm_right",7)):
        sub["/hdas/feedback_"+group](JointState(position=[0.1]*count))
    node.publish_snapshot()
    assert node.ready_pub.publish.call_args.args[0].data
    assert len(pub["/r1pro/real/fixed/joint_states"].publish.call_args.args[0].position) == 18
    node.arrivals["torso"] -= 1.
    node.publish_snapshot()
    assert not node.ready_pub.publish.call_args.args[0].data
    node.robot_description_cb(String(data="<ros2_control/>"))
    node.control_description_pub.publish.assert_not_called()
    node.robot_description_cb(String(data="<ros2_control><param>/isaac/joint_states</param><param>/isaac/joint_command</param></ros2_control>"))
    desc = node.control_description_pub.publish.call_args.args[0].data
    assert "/r1pro/real/fixed/joint_command" in desc and "/isaac/" not in desc


def test_mobile_ports_unchanged(make_node):
    _, sub, pub = make_node(RealStateAdapter)
    assert "/localization/odom_results" in sub and "/isaac/joint_states" in pub
    _, sub, _ = make_node(RealCommandAdapter)
    assert "/cmd_vel" in sub and "/isaac/joint_command" in sub


def arm_command(value):
    return JointState(name=list(MODEL_JOINT_NAMES), position=[value]+[0.]*17)


def arm_fresh_session(node):
    node.measured_cb(arm_command(0.))
    node.ready_cb(Bool(data=True))
    node.control_mode = 0
    node.fsm_cb(Int32(data=2))
    node.begin_safety_rearm(time.monotonic())
    node.command_cb(arm_command(0.04))
    node.targets_ready_cb(Bool(data=True))
    node.fsm_cb(Int32(data=3))
    node.publish_commands()
    assert node.ocs_rearm.blocks_commands
    node.command_cb(arm_command(0.01))
    if not node.fixed_base:
        node.base_cb(Twist())
    node.publish_commands()
    assert node.last_gate == ("ACTIVE", "ready")


@pytest.mark.parametrize("fixed_base", [True, False], ids=["18d", "21d"])
@pytest.mark.parametrize("code,description", [
    (8192, "BOARD_OVER_TEMPERATURE"),
    (131072, "BLOCKAGE_PROTECTION"),
])
def test_torso_status_stops_active_session_before_logging(make_node, fixed_base, code, description):
    node, sub, pub = make_node(RealCommandAdapter, fixed_base=fixed_base,
                               dry_run=False, motion_enabled=True)
    arm_fresh_session(node)
    receive = sub["/hdas/feedback_status_torso"]
    status = FeedbackStatus(name_id="TORSO_ERROR", errors=[
        FeedbackStatusDetail(name=f"w{i}") for i in range(1, 5)])
    receive(status)
    assert not node.safety_arbiter.stopped
    assert node.torso_pub.publish.call_args.args[0].position[0] == 0.01
    measured = [0.001 * i for i in range(1, 19)]
    node.measured_cb(JointState(name=list(MODEL_JOINT_NAMES), position=measured))
    reason = f"hardware_error:torso:w1:{code}:{description}"

    def verify_stop_before_disk_io(event):
        assert event["error_code"] == code and event["joint"] == "w1"
        assert node.safety_arbiter.state == "STOPPED_LATCHED"
        assert node.ocs2_emergency_stop_pub.publish.call_args.args[0].data
        assert node.fsm_command_pub.publish.call_args.args[0].data == 2
        assert node.operator_pause_pub.publish.call_args.args[0].data
        assert node.last_gate == ("HOLD", reason)
        assert node.last_sent_upper == tuple(measured)
        if fixed_base:
            assert "/motion_target/target_speed_chassis" not in pub
        else:
            assert node.base_pub.publish.call_args.args[0].twist == Twist()
        raise OSError("simulated disk full")

    node.safety_history.dump.side_effect = verify_stop_before_disk_io
    status.errors[0].error_code = code
    status.errors[0].error_description = [description]
    receive(status)
    receive(status)
    status.errors[0].error_code = 0
    status.errors[0].error_description = []
    receive(status)
    node.request_safety_resume("vr_mode_0", time.monotonic())
    node.fsm_cb(Int32(data=3))
    node.command_cb(arm_command(0.03))
    node.measured_cb(arm_command(0.02))
    node.publish_commands()
    assert node.last_gate == ("HOLD", reason)
    assert node.last_sent_upper == tuple(measured)
    assert node.safety_arbiter.stopped
    node.safety_history.dump.assert_called_once()
    node.ocs2_emergency_stop_pub.publish.assert_called_once()


def test_fixed_torso_fault_in_pause_does_not_assume_blockage(make_node):
    node, sub, _ = make_node(RealCommandAdapter, fixed_base=True, dry_run=True)
    node.request_safety_pause("vr_mode_2", time.monotonic())
    sub["/hdas/feedback_status_torso"](FeedbackStatus(name_id="TORSO_ERROR", errors=[
        FeedbackStatusDetail(name="w1"), FeedbackStatusDetail(name="w4", error_code=4)]))
    assert node.safety_arbiter.stopped
    assert node.safety_arbiter.reason == "hardware_error:torso:w4:4:UNSPECIFIED"
    node.ocs2_emergency_stop_pub.publish.assert_called_once()


def test_fixed_active_pause_and_stop_have_no_base_port(make_node):
    node, sub, pub = make_node(RealCommandAdapter, fixed_base=True, dry_run=False, motion_enabled=True)
    assert "/cmd_vel" not in sub and "/isaac/joint_command" not in sub
    assert "/r1pro/real/fixed/joint_command" in sub
    stray = Twist()
    stray.linear.x, stray.angular.z = 1., -1.
    node.base_cb(stray)
    assert "base" not in node.command_stamps
    node.latest_base = stray
    assert "/hdas/feedback_status_chassis" not in sub
    assert "/motion_target/target_speed_chassis" not in pub
    assert "/r1pro/real/base_motion_state" not in pub
    assert "/hdas/feedback_status_torso" in sub
    arm_fresh_session(node)
    assert node.torso_pub.publish.call_args.args[0].position[0] == 0.01
    assert len(node.left_pub.publish.call_args.args[0].position) == 7
    assert len(node.right_pub.publish.call_args.args[0].position) == 7
    node.request_safety_pause("left_disconnect", time.monotonic())
    node.publish_commands()
    assert node.safety_arbiter.paused
    node.request_safety_resume("left_disconnect", time.monotonic())
    arm_fresh_session(node)
    node.command_cb(arm_command(0.35))
    node.publish_commands()
    assert node.safety_arbiter.stopped
    assert node.torso_pub.publish.call_args.args[0].position[0] == 0.


def test_fixed_monitor_has_no_base_ports(make_node):
    node, sub, _ = make_node(Monitor, fixed_base=True)
    assert "/r1pro/real/fixed/joint_command" in sub
    assert not any("chassis" in topic or "odom" in topic or "cmd_vel" in topic for topic in sub)
    node.report()


def test_fixed_dry_run_publishes_no_motion(make_node):
    node, _, pub = make_node(RealCommandAdapter, fixed_base=True, motion_enabled=True, dry_run=True)
    arm_fresh_session(node)
    node.publish_commands()
    for name, publisher in pub.items():
        if name.startswith("/motion_target/"):
            publisher.publish.assert_not_called()
