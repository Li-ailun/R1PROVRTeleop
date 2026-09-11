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
        self.received = {"left": [], "right": []}
        self.target_subscriptions = [
            self.create_subscription(
                PoseStamped,
                f"/{side}_target/stamped",
                lambda msg, arm=side: self.received[arm].append(msg),
                10,
            )
            for side in ("left", "right")
        ]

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
        assert not node.received["left"] and not node.received["right"], \
            "HOLD target was incorrectly forwarded"

        node.publish_state(3)
        spin_for(node, 0.5)
        assert len(node.received["left"]) == 1 and len(node.received["right"]) == 1, \
            "initial synchronized pair was not forwarded"
        left_stamp = node.received["left"][-1].header.stamp
        right_stamp = node.received["right"][-1].header.stamp
        assert (left_stamp.sec, left_stamp.nanosec) == (right_stamp.sec, right_stamp.nanosec), \
            "initial pair did not share one timestamp"

        send_target(0.216)
        spin_for(node, 0.5)
        assert len(node.received["left"]) == 2 and len(node.received["right"]) == 2, \
            "single-sphere update did not refresh the complete pair"
        assert abs(node.received["left"][-1].pose.position.x - 0.216) < 1.0e-9
        assert abs(node.received["right"][-1].pose.position.x - (-0.034)) < 1.0e-9

        node.publish_state(2)
        send_target(-0.024)
        spin_for(node, 0.5)
        assert len(node.received["left"]) == 2 and len(node.received["right"]) == 2, \
            "disarmed target was forwarded"
        print("[PASS] HOLD blocks both sphere targets")
        print("[PASS] FSM=3 opens left/right targets as one timestamped pair")
        print("[PASS] either sphere update refreshes the complete pair")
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
