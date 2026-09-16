"""Gate and translate unchanged OCS2 outputs to official R1 Pro commands."""

import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, String

from .core import (FreshnessPolicy, JointStepGuard, MODEL_JOINT_NAMES,
                   apply_joint_step_safety, evaluate_gate,
                   from_topic_hardware_command, positions_in_name_order,
                   split_model_command)


FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class RealCommandAdapter(Node):
    def __init__(self):
        super().__init__("r1pro_real_command_adapter")
        self.declare_parameter("motion_enabled", False)
        self.declare_parameter("dry_run", True)
        self.declare_parameter("state_timeout", 0.25)
        self.declare_parameter("command_timeout", 0.15)
        self.declare_parameter("publish_rate_hz", 100.0)
        self.declare_parameter("max_joint_step_deg", 8.0)
        self.motion_enabled = bool(self.get_parameter("motion_enabled").value)
        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.policy = FreshnessPolicy(
            float(self.get_parameter("state_timeout").value),
            float(self.get_parameter("command_timeout").value))
        rate = float(self.get_parameter("publish_rate_hz").value)
        self.joint_step_guard = JointStepGuard(
            float(self.get_parameter("max_joint_step_deg").value))
        self.state_stamps = {}
        self.command_stamps = {}
        self.fsm_state = None
        self.latest_measured = None
        self.latest_command = None
        self.latest_base = Twist()
        self.last_gate = None
        self.tick = 0

        self.base_pub = self.create_publisher(
            TwistStamped, "/motion_target/target_speed_chassis", 10)
        self.torso_pub = self.create_publisher(
            JointState, "/motion_target/target_joint_state_torso", 10)
        self.left_pub = self.create_publisher(
            JointState, "/motion_target/target_joint_state_arm_left", 10)
        self.right_pub = self.create_publisher(
            JointState, "/motion_target/target_joint_state_arm_right", 10)
        self.gate_pub = self.create_publisher(String, "/r1pro/real/gate_state", 1)
        self.create_subscription(JointState, "/isaac/joint_command", self.command_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self.base_cb, 10)
        self.create_subscription(JointState, "/r1pro/real/joint_states", self.measured_cb, 10)
        self.create_subscription(Bool, "/r1pro/real/state_ready", self.ready_cb, 10)
        self.create_subscription(Int32, "/fsm_state", self.fsm_cb, FSM_QOS)
        self.create_timer(1.0 / rate, self.publish_commands)

    def command_cb(self, msg):
        try:
            ordered = positions_in_name_order(msg.name, msg.position, MODEL_JOINT_NAMES)
            self.latest_command = from_topic_hardware_command(ordered)
            self.command_stamps["joints"] = time.monotonic()
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=1.0)

    def base_cb(self, msg):
        self.latest_base = msg
        self.command_stamps["base"] = time.monotonic()

    def measured_cb(self, msg):
        try:
            self.latest_measured = positions_in_name_order(
                msg.name, msg.position, MODEL_JOINT_NAMES)
            if self.joint_step_guard.reference is None:
                self.joint_step_guard.reset(self.latest_measured)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=1.0)

    def ready_cb(self, msg):
        now = time.monotonic()
        if msg.data:
            for name in ("odom", "torso", "left", "right"):
                self.state_stamps[name] = now
        else:
            self.state_stamps.clear()

    def fsm_cb(self, msg):
        new_state = int(msg.data)
        reset = self.joint_step_guard.update_fsm(new_state, self.latest_measured)
        if reset and new_state == 3:
            self.get_logger().info(
                "Joint-step safety reinitialized from latest measured pose; "
                f"{self.joint_step_guard.max_step_deg:g}-degree latch cleared")
        self.fsm_state = new_state

    def joint_message(self, names, positions):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.name = list(names)
        msg.position = list(positions)
        return msg

    def publish_zero_base(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        self.base_pub.publish(msg)

    def publish_commands(self):
        now = time.monotonic()
        gate = evaluate_gate(now, self.state_stamps, self.command_stamps,
                             self.fsm_state, self.motion_enabled, self.policy)
        if self.latest_command is None or self.latest_measured is None:
            decision = None
            gate_state, gate_reason = "HOLD", "joint_step_data_unavailable"
        else:
            was_latched = self.joint_step_guard.latched
            decision = apply_joint_step_safety(
                gate.state, gate.reason, self.joint_step_guard,
                self.latest_command, self.latest_measured, MODEL_JOINT_NAMES)
            gate_state, gate_reason = decision.state, decision.reason
            if decision.violation is not None and not was_latched:
                violation = decision.violation
                self.get_logger().error(
                    "\033[91m[JOINT STEP SAFETY] LATCHED HOLD: "
                    f"joint={violation.joint_name} "
                    f"reference={violation.previous:+.6f} rad "
                    f"command={violation.current:+.6f} rad "
                    f"delta={violation.delta_deg:.3f} deg "
                    f"threshold={violation.threshold_deg:.3f} deg "
                    f"reason={decision.reason}; complete torso+left+right frame "
                    "rejected, measured-position HOLD selected, base zero selected. "
                    "Leave FSM=3 and re-enter FSM=3 to reinitialize.\033[0m")
        current_gate = (gate_state, gate_reason)
        if current_gate != self.last_gate:
            self.get_logger().warning(
                f"command gate={gate_state}: {gate_reason}")
            self.last_gate = current_gate
        status = String()
        status.data = f"{gate_state}:{gate_reason}"
        self.gate_pub.publish(status)

        # Observation-only commissioning mode: publishers exist for graph
        # inspection, but no message is sent to any official motion topic.
        if self.dry_run:
            if decision is not None and decision.state == "ACTIVE":
                self.joint_step_guard.commit(self.latest_command)
            return

        positions = None if decision is None else decision.upper_body_positions
        if positions is not None:
            groups = split_model_command(positions)
            self.torso_pub.publish(self.joint_message(*groups["torso"]))
            self.left_pub.publish(self.joint_message(*groups["left"]))
            self.right_pub.publish(self.joint_message(*groups["right"]))
            if decision.state == "ACTIVE":
                self.joint_step_guard.commit(self.latest_command)

        if decision is None or decision.zero_base:
            self.publish_zero_base()
            return
        self.tick += 1
        if self.tick % 2:
            return
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist = self.latest_base
        self.base_pub.publish(msg)

    def destroy_node(self):
        if not self.dry_run:
            for _ in range(5):
                self.publish_zero_base()
        super().destroy_node()


def main():
    rclpy.init()
    node = RealCommandAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
