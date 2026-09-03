#!/usr/bin/env python3
"""Bridge Isaac target gizmos to FiveAges native Humble target topics."""

import json
import math
import socket
import time
import traceback

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


MAX_TARGET_PACKETS_PER_TICK = 32


class IsaacTargetRosBridge(Node):
    def __init__(self):
        super().__init__("isaac_ee_target_gizmos")
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind(("127.0.0.1", 49153))
        self.socket.setblocking(False)
        self.isaac_address = ("127.0.0.1", 49152)
        self.current_pose_period = 0.2
        self.last_current_pose_send = {"left": 0.0, "right": 0.0}
        self.first_target_received = {"left": False, "right": False}
        # rclpy.node.Node already exposes a read-only `publishers` property.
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
        self.get_logger().info("Isaac target bridge ready on UDP 49152/49153")

    @staticmethod
    def pose_tuple(msg):
        p, q = msg.pose.position, msg.pose.orientation
        return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)

    @staticmethod
    def normalized_pose(pose):
        try:
            values = tuple(float(value) for value in pose)
        except (TypeError, ValueError):
            return None
        if len(values) != 7 or not all(math.isfinite(value) for value in values):
            return None
        quaternion_norm = math.sqrt(sum(value * value for value in values[3:]))
        if quaternion_norm < 1.0e-8:
            return None
        return values[:3] + tuple(value / quaternion_norm for value in values[3:])

    def forward_current_pose(self, side, msg):
        now = time.monotonic()
        if now - self.last_current_pose_send[side] < self.current_pose_period:
            return
        pose = self.normalized_pose(self.pose_tuple(msg))
        if pose is None:
            self.get_logger().warning(f"Ignored invalid {side} current_pose")
            return
        packet = json.dumps(
            {"kind": "current", "side": side, "pose": pose},
            separators=(",", ":"),
        ).encode("utf-8")
        self.socket.sendto(packet, self.isaac_address)
        self.last_current_pose_send[side] = now

    def receive_targets(self):
        latest = {}
        for _ in range(MAX_TARGET_PACKETS_PER_TICK):
            try:
                payload, _ = self.socket.recvfrom(4096)
            except BlockingIOError:
                break
            try:
                data = json.loads(payload.decode("utf-8"))
                side = data.get("side")
                pose = self.normalized_pose(data.get("pose"))
                if (
                    data.get("kind") != "target"
                    or side not in self.target_publishers
                    or pose is None
                ):
                    continue
                latest[side] = pose
            except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError):
                self.get_logger().warning("Ignored malformed Isaac target packet")

        for side, pose in latest.items():
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pose[:3]
            (
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ) = pose[3:]
            self.target_publishers[side].publish(msg)
            if not self.first_target_received[side]:
                self.get_logger().info(
                    f"Forwarded first {side} Isaac target to "
                    f"/{side}_target/stamped"
                )
                self.first_target_received[side] = True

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
    except BaseException:
        traceback.print_exc()
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
