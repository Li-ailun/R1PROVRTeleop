"""Normalize R1 Pro feedback for the unchanged topic-based OCS2 hardware."""

import copy
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from .ros_runtime import run_node
from .core import (FIXED_JOINT_COMMAND, FIXED_JOINT_STATE, FreshnessPolicy,
                   MODEL_JOINT_NAMES, apply_body_to_base_translation,
                   assemble_model_state, to_topic_hardware_state,
                   yaw_from_quaternion)


class RealStateAdapter(Node):
    def __init__(self):
        super().__init__("r1pro_real_state_adapter")
        self.declare_parameter("publish_rate_hz", 100.0)
        self.declare_parameter("state_timeout", 0.25)
        self.declare_parameter("compensate_body_to_base", False)
        self.declare_parameter("body_to_base_x", 0.046)
        self.declare_parameter("body_to_base_y", 0.0)
        self.rate = float(self.get_parameter("publish_rate_hz").value)
        self.timeout = float(self.get_parameter("state_timeout").value)
        self.compensate = bool(self.get_parameter("compensate_body_to_base").value)
        self.body_to_base_x = float(self.get_parameter("body_to_base_x").value)
        self.body_to_base_y = float(self.get_parameter("body_to_base_y").value)
        if self.rate <= 0.0 or self.timeout <= 0.0:
            raise ValueError("publish_rate_hz and state_timeout must be positive")

        self.declare_parameter("fixed_base", False)
        self.fixed_base = bool(self.get_parameter("fixed_base").value)
        self.samples = dict.fromkeys(FreshnessPolicy(fixed_base=self.fixed_base).state_names)
        self.arrivals = {name: None for name in self.samples}
        if not self.fixed_base:
            self.odom_pub = self.create_publisher(Odometry, "/r1pro/real/odom", 10)
        self.normalized_pub = self.create_publisher(JointState, "/r1pro/real/joint_states", 10)
        # Internal compatibility port consumed by the unchanged model Xacro.
        state_port = FIXED_JOINT_STATE if self.fixed_base else "/isaac/joint_states"
        self.hardware_pub = self.create_publisher(JointState, state_port, 10)
        self.ready_pub = self.create_publisher(Bool, "/r1pro/real/state_ready", 1)
        description_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.control_description_pub = self.create_publisher(
            String, "/r1pro/real/control_robot_description", description_qos)
        self.description_forwarded = False

        if not self.fixed_base:
            self.create_subscription(Odometry, "/localization/odom_results",
                                     lambda msg: self._store("odom", msg), qos_profile_sensor_data)
        self.create_subscription(JointState, "/hdas/feedback_torso",
                                 lambda msg: self._store("torso", msg), qos_profile_sensor_data)
        self.create_subscription(JointState, "/hdas/feedback_arm_left",
                                 lambda msg: self._store("left", msg), qos_profile_sensor_data)
        self.create_subscription(JointState, "/hdas/feedback_arm_right",
                                 lambda msg: self._store("right", msg), qos_profile_sensor_data)
        self.create_subscription(
            String, "/r1pro/ocs2/robot_description",
            self.robot_description_cb, description_qos)
        self.create_timer(1.0 / self.rate, self.publish_snapshot)

    def robot_description_cb(self, message):
        if "<ros2_control" not in message.data:
            self.get_logger().error(
                "Refusing robot_description without <ros2_control> for controller_manager",
                throttle_duration_sec=1.0)
            return
        if self.fixed_base:
            # Rewrite only the hardware ports in the local control description.
            data = message.data
            for old, new in (("/isaac/joint_states", FIXED_JOINT_STATE),
                             ("/isaac/joint_command", FIXED_JOINT_COMMAND)):
                if data.count(f">{old}<") != 1:
                    self.get_logger().error(f"Missing or ambiguous hardware port {old}")
                    return
                data = data.replace(f">{old}<", f">{new}<")
            message = String(data=data)
        self.control_description_pub.publish(message)
        if not self.description_forwarded:
            self.get_logger().info(
                "Forwarded isolated local control URDF to controller_manager")
            self.description_forwarded = True

    def _store(self, name, message):
        self.samples[name] = message
        self.arrivals[name] = time.monotonic()

    def is_ready(self, now):
        return all(stamp is not None and 0.0 <= now - stamp <= self.timeout
                   for stamp in self.arrivals.values())

    def normalized_odom(self, source):
        result = copy.deepcopy(source)
        if not self.compensate:
            return result
        p, q = result.pose.pose.position, result.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        p.x, p.y = apply_body_to_base_translation(
            p.x, p.y, yaw, self.body_to_base_x, self.body_to_base_y)
        result.child_frame_id = "base_link"
        return result

    def publish_snapshot(self):
        now = time.monotonic()
        ready = Bool()
        ready.data = self.is_ready(now)
        if not ready.data:
            self.ready_pub.publish(ready)
            return
        try:
            positions = assemble_model_state(
                self.samples["torso"].position, self.samples["left"].position,
                self.samples["right"].position)
        except ValueError as error:
            ready.data = False
            self.ready_pub.publish(ready)
            self.get_logger().error(str(error), throttle_duration_sec=1.0)
            return
        self.ready_pub.publish(ready)
        stamp = self.get_clock().now().to_msg()
        normalized = JointState()
        normalized.header.stamp = stamp
        normalized.header.frame_id = "base_link"
        normalized.name = list(MODEL_JOINT_NAMES)
        normalized.position = list(positions)
        self.normalized_pub.publish(normalized)
        hardware = copy.deepcopy(normalized)
        hardware.position = list(to_topic_hardware_state(positions))
        self.hardware_pub.publish(hardware)
        if not self.fixed_base:
            self.odom_pub.publish(self.normalized_odom(self.samples["odom"]))


def main():
    run_node(RealStateAdapter)


if __name__ == "__main__":
    main()
