#!/usr/bin/env python3
"""Toggle the two Isaac grippers from the live VrPose button edges."""

import json
import os
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from sim_gripper_core import SimGripperToggleController


JOINTS = {
    "left": ("left_gripper_joint", "left_gripper_joint2"),
    "right": ("right_gripper_joint", "right_gripper_joint2"),
}


class SimGripperAdapter(Node):
    def __init__(self):
        super().__init__("r1pro_sim_gripper_adapter")
        settings = dict(
            closed_threshold_m=float(os.environ["R1PRO_SIM_GRIPPER_THRESHOLD_M"]),
            open_threshold_m=float(os.environ["R1PRO_SIM_GRIPPER_THRESHOLD_M"]),
            closed_target_m=float(os.environ["R1PRO_SIM_GRIPPER_CLOSED_TARGET_M"]),
            open_target_m=float(os.environ["R1PRO_SIM_GRIPPER_OPEN_TARGET_M"]),
            command_rate_hz=float(os.environ["R1PRO_SIM_GRIPPER_COMMAND_RATE_HZ"]),
            command_timeout_sec=float(os.environ["R1PRO_SIM_GRIPPER_COMMAND_TIMEOUT_SEC"]),
        )
        self.controllers = {
            side: SimGripperToggleController(**settings)
            for side in JOINTS
        }
        self.publisher = self.create_publisher(
            JointState, "/isaac/joint_command", 10)
        self.create_subscription(
            JointState, "/isaac/joint_states", self.feedback_callback, 20)
        self.create_subscription(
            String, "/r1pro/sim/vr_frame", self.vr_callback, 20)
        self.create_timer(0.005, self.publish_pending)
        self.get_logger().info(
            "Simulation gripper toggle ready: mode0 false->true edges, "
            f"closed={settings['closed_target_m']:.3f} m, "
            f"open={settings['open_target_m']:.3f} m"
        )

    def feedback_callback(self, message):
        values = dict(zip(message.name, message.position))
        for side, names in JOINTS.items():
            if names[0] in values:
                self.controllers[side].observe_feedback(values[names[0]])

    def vr_callback(self, message):
        try:
            frame = json.loads(message.data)
            mode = int(frame.get("control_mode", -1))
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        now = time.monotonic()
        for side in JOINTS:
            target = self.controllers[side].update_button(
                frame.get(f"{side}_gripper_close", False),
                mode=mode,
                now=now,
            )
            if target is not None:
                self.get_logger().info(
                    f"{side} gripper toggle -> {target:.3f} m"
                )

    def publish_pending(self):
        now = time.monotonic()
        for side, names in JOINTS.items():
            target = self.controllers[side].next_command(now)
            if target is None:
                continue
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = list(names)
            message.position = [target, target]
            self.publisher.publish(message)


def main():
    rclpy.init()
    node = SimGripperAdapter()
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
