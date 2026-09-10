#!/usr/bin/env python3
"""Isolated integration test for dual-sphere FSM gating and unrestricted targets."""

import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Int32


ROS_UDP_PORT = int(os.environ.get("R1PRO_TARGET_ROS_UDP_PORT", "49253"))
FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Harness(Node):
    def __init__(self):
        super().__init__("dual_sphere_bridge_test")
        self.current_publishers = {
            side: self.create_publisher(PoseStamped, f"/{side}_current_pose", 10)
            for side in ("left", "right")
        }
        self.fsm_publisher = self.create_publisher(Int32, "/fsm_state", FSM_QOS)
        self.enable_publisher = self.create_publisher(Bool, "/r1pro/sphere_enable", 10)
        self.received = []
        self.subscription = self.create_subscription(
            PoseStamped, "/left_target/stamped", self.received.append, 10
        )

    def publish_state(self, state):
        fsm = Int32()
        fsm.data = state
        left = PoseStamped()
        left.header.frame_id = "base_link"
        left.pose.position.x = -0.034
        left.pose.position.y = 0.252
        left.pose.position.z = 0.638
        left.pose.orientation.y = 0.70710678
        left.pose.orientation.w = 0.70710678
        right = PoseStamped()
        right.header.frame_id = "base_link"
        right.pose.position.x = -0.034
        right.pose.position.y = -0.252
        right.pose.position.z = 0.638
        right.pose.orientation.y = 0.70710678
        right.pose.orientation.w = 0.70710678
        for _ in range(10):
            self.fsm_publisher.publish(fsm)
            self.current_publishers["left"].publish(left)
            self.current_publishers["right"].publish(right)
            rclpy.spin_once(self, timeout_sec=0.05)

    def publish_enable(self, enabled):
        message = Bool()
        message.data = enabled
        for _ in range(10):
            self.enable_publisher.publish(message)
            rclpy.spin_once(self, timeout_sec=0.05)


def send_target(x):
    packet = json.dumps(
        {
            "kind": "target",
            "side": "left",
            "pose": [x, 0.252, 0.638, 0.0, 0.70710678, 0.0, 0.70710678],
        }
    ).encode("utf-8")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.sendto(packet, ("127.0.0.1", ROS_UDP_PORT))


def spin_for(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)


def main():
    bridge = Path(__file__).with_name("isaac_target_ros_bridge.py")
    process = subprocess.Popen([sys.executable, str(bridge)])
    rclpy.init()
    node = Harness()
    try:
        discovery_deadline = time.monotonic() + 15.0
        while node.count_publishers("/left_target/stamped") < 1:
            if process.poll() is not None:
                raise RuntimeError("sphere bridge exited during startup")
            if time.monotonic() >= discovery_deadline:
                raise TimeoutError("sphere bridge was not discovered")
            rclpy.spin_once(node, timeout_sec=0.1)
        node.publish_state(2)
        send_target(-0.014)
        spin_for(node, 0.5)
        assert not node.received, "HOLD target was incorrectly forwarded"

        node.publish_state(3)
        node.publish_enable(True)
        send_target(-0.014)
        spin_for(node, 0.5)
        assert len(node.received) == 1, "safe armed target was not forwarded"

        send_target(0.216)
        spin_for(node, 0.5)
        assert len(node.received) == 2, "large armed target was not forwarded"

        node.publish_state(2)
        send_target(-0.024)
        spin_for(node, 0.5)
        assert len(node.received) == 2, "disarmed target was forwarded"
        print("[PASS] HOLD blocks sphere targets")
        print("[PASS] OCS2 forwards sphere targets after idle-gate enable")
        print("[PASS] large sphere translations are unrestricted")
        print("[PASS] returning to HOLD disarms sphere targets")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait(timeout=5.0)


if __name__ == "__main__":
    main()
