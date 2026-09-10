#!/usr/bin/env python3
"""Direct bridge between Isaac dual spheres and 21D OCS2 targets."""

import json
import math
import os
import socket
import time
import traceback

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


ISAAC_PORT = int(os.environ.get("R1PRO_TARGET_ISAAC_UDP_PORT", "49152"))
ROS_PORT = int(os.environ.get("R1PRO_TARGET_ROS_UDP_PORT", "49153"))
MAX_PACKETS_PER_TICK = 32


def normalize_pose(pose):
    try:
        values = tuple(float(value) for value in pose)
    except (TypeError, ValueError):
        return None
    if len(values) != 7 or not all(math.isfinite(value) for value in values):
        return None
    norm = math.sqrt(sum(value * value for value in values[3:]))
    if norm < 1.0e-8:
        return None
    return values[:3] + tuple(value / norm for value in values[3:])


class IsaacTargetRosBridge(Node):
    def __init__(self):
        super().__init__("isaac_ee_target_gizmos")
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind(("127.0.0.1", ROS_PORT))
        self.socket.setblocking(False)
        self.isaac_address = ("127.0.0.1", ISAAC_PORT)
        self.current_pose_period = 0.1
        self.last_current_pose_send = {"left": 0.0, "right": 0.0}
        self.current_pose = {"left": None, "right": None}
        self.first_forwarded = {"left": False, "right": False}

        self.target_publishers = {
            side: self.create_publisher(PoseStamped, f"/{side}_target/stamped", 10)
            for side in ("left", "right")
        }
        self.pose_subscriptions = [
            self.create_subscription(
                PoseStamped,
                f"/{side}_current_pose",
                lambda msg, arm=side: self.forward_current_pose(arm, msg),
                10,
            )
            for side in ("left", "right")
        ]
        self.create_timer(0.01, self.receive_targets)
        self.get_logger().info(
            "21D direct dual-sphere bridge ready; translation and rotation are unrestricted"
        )

    @staticmethod
    def pose_tuple(msg):
        p, q = msg.pose.position, msg.pose.orientation
        return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)

    def forward_current_pose(self, side, msg):
        pose = normalize_pose(self.pose_tuple(msg))
        if pose is None:
            self.get_logger().warning(f"Ignored invalid {side} current_pose")
            return
        self.current_pose[side] = pose
        now = time.monotonic()
        if now - self.last_current_pose_send[side] < self.current_pose_period:
            return
        packet = json.dumps(
            {"kind": "current", "side": side, "pose": pose}, separators=(",", ":")
        ).encode("utf-8")
        self.socket.sendto(packet, self.isaac_address)
        self.last_current_pose_send[side] = now

    def receive_targets(self):
        latest = {}
        for _ in range(MAX_PACKETS_PER_TICK):
            try:
                payload, _ = self.socket.recvfrom(4096)
            except BlockingIOError:
                break
            try:
                data = json.loads(payload.decode("utf-8"))
                side = data.get("side")
                pose = normalize_pose(data.get("pose"))
                if data.get("kind") == "target" and side in self.target_publishers and pose:
                    latest[side] = pose
            except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError):
                self.get_logger().warning("Ignored malformed Isaac target packet")

        for side, pose in latest.items():
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            # In the type-4 OCS2 model these numeric FK/target coordinates are
            # odom-aligned.  The controller's existing reference manager names
            # that optimization frame base_link, so retain that contract here.
            msg.header.frame_id = "base_link"
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pose[:3]
            (
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ) = pose[3:]
            self.target_publishers[side].publish(msg)
            if not self.first_forwarded[side]:
                self.get_logger().warning(
                    f"Forwarded first {side} sphere target to /{side}_target/stamped"
                )
                self.first_forwarded[side] = True

    def destroy_node(self):
        self.socket.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = IsaacTargetRosBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            traceback.print_exc()
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
