#!/usr/bin/env python3
"""Read the real Galaxea /vr_pose DDS topic and export only VR frames locally."""

import json
import os
import socket

import rclpy
from rclpy.node import Node
from teleoperation_msg_ros2.msg import VrPose


class VrIngress(Node):
    def __init__(self):
        super().__init__("r1pro_vr_pose_udp_ingress")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.destination = ("127.0.0.1", int(os.getenv("R1PRO_VR_FRAME_UDP_PORT", "49156")))
        self.frames = 0
        self.create_subscription(VrPose, "/vr_pose", self.callback, 10)
        self.get_logger().info("Waiting for real /vr_pose; exporting frames only to localhost UDP")

    def callback(self, msg):
        packet = {
            "poses": {
                "left": [list(msg.left_position), list(msg.left_quaternion)],
                "right": [list(msg.right_position), list(msg.right_quaternion)],
                "body": [list(msg.head_position), list(msg.head_quaternion)],
            },
            "control_mode": int(msg.control_mode),
            "x_vel": float(msg.x_vel),
            "y_vel": float(msg.y_vel),
            "angular_vel": float(msg.angular_vel),
            "engage": bool(msg.engage_by_operator),
            "disengage": bool(msg.disengage_by_operator),
            "left_disconnect": bool(msg.left_disconnect_pressed),
            "right_disconnect": bool(msg.right_disconnect_pressed),
            "left_gripper_close": bool(msg.left_gripper_close),
            "right_gripper_close": bool(msg.right_gripper_close),
        }
        self.sock.sendto(json.dumps(packet, separators=(",", ":")).encode(), self.destination)
        self.frames += 1
        if self.frames == 1:
            self.get_logger().info("Received first /vr_pose frame")

    def destroy_node(self):
        self.sock.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = VrIngress()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
