"""Toggle the real R1 Pro grippers from rising-edge VR button signals."""

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from teleoperation_msg_ros2.msg import VrPose

from .gripper_core import GripperToggleController


class RealGripperAdapter(Node):
    def __init__(self):
        super().__init__("r1pro_real_gripper_adapter")
        defaults = {
            "motion_enabled": False,
            "dry_run": True,
            "closed_threshold": 50.0,
            "open_threshold": 50.0,
            "closed_target": 0.0,
            "open_target": 80.0,
            "feedback_timeout_sec": 0.25,
            "command_rate_hz": 30.0,
            "command_timeout_sec": 3.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        parameters = {name: self.get_parameter(name).value for name in defaults}
        self.motion_enabled = bool(parameters.pop("motion_enabled"))
        self.dry_run = bool(parameters.pop("dry_run"))
        rate = float(parameters["command_rate_hz"])
        self.controllers = {
            side: GripperToggleController(**parameters)
            for side in ("left", "right")
        }
        self.command_publishers = {
            side: self.create_publisher(
                JointState, f"/motion_target/target_position_gripper_{side}", 10)
            for side in self.controllers
        }
        self.status_pub = self.create_publisher(
            String, "/r1pro/real/gripper_state", 10)
        for side in self.controllers:
            self.create_subscription(
                JointState, f"/hdas/feedback_gripper_{side}",
                lambda msg, selected=side: self.feedback_cb(selected, msg), 10)
        self.create_subscription(VrPose, "/vr_pose", self.vr_cb, 10)
        self.create_timer(1.0 / rate, self.publish_commands)
        self.last_status = None

    def feedback_cb(self, side, msg):
        if not msg.position:
            self.get_logger().error(
                f"[GRIPPER-{side.upper()}] feedback position is empty",
                throttle_duration_sec=1.0)
            return
        try:
            self.controllers[side].observe_feedback(
                float(msg.position[0]), time.monotonic())
        except ValueError as error:
            self.get_logger().error(
                f"[GRIPPER-{side.upper()}] {error}", throttle_duration_sec=1.0)

    def vr_cb(self, msg):
        now = time.monotonic()
        mode = int(msg.control_mode)
        buttons = {
            "left": bool(msg.left_gripper_close),
            "right": bool(msg.right_gripper_close),
        }
        for side, pressed in buttons.items():
            controller = self.controllers[side]
            target = controller.update_button(pressed, mode, now)
            if target is not None:
                action = "OPEN" if target == controller.open_target else "CLOSE"
                disposition = ("DRY-RUN" if self.dry_run else
                               "BLOCKED motion_disabled" if not self.motion_enabled
                               else "ACTIVE")
                self.get_logger().warning(
                    f"[GRIPPER-{side.upper()}] rising edge in mode0: {action}, "
                    f"target={target:g}, gate={disposition}")
            elif controller.last_rejection:
                self.get_logger().error(
                    f"\033[91m[GRIPPER-{side.upper()}] toggle rejected: "
                    f"{controller.last_rejection}\033[0m")

    def command_message(self, target):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position = [float(target)]
        return msg

    def publish_status(self):
        parts = []
        for side, controller in self.controllers.items():
            state = controller.stable_state or "UNKNOWN"
            target = ("idle" if controller.pending_target is None
                      else f"{controller.pending_target:g}")
            parts.append(f"{side}={state},target={target}")
        status = " ".join(parts)
        if status != self.last_status:
            msg = String()
            msg.data = status
            self.status_pub.publish(msg)
            self.last_status = status

    def publish_commands(self):
        now = time.monotonic()
        for side, controller in self.controllers.items():
            previous_rejection = controller.last_rejection
            target = controller.next_command(now)
            if (controller.last_rejection == "command_timeout"
                    and previous_rejection != "command_timeout"):
                self.get_logger().error(
                    f"\033[91m[GRIPPER-{side.upper()}] command timed out; "
                    "falling back to the latest feedback-derived hold target\033[0m")
            if target is None or self.dry_run or not self.motion_enabled:
                continue
            self.command_publishers[side].publish(self.command_message(target))
        self.publish_status()


def main():
    rclpy.init()
    node = RealGripperAdapter()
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
