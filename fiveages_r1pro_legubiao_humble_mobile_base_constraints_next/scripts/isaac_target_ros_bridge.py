#!/usr/bin/env python3
"""Direct bridge between three Isaac targets and 21D BODY_TRACKING."""

import json
import math
import os
import socket
import time
import traceback

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int32


ISAAC_PORT = int(os.environ.get("R1PRO_TARGET_ISAAC_UDP_PORT", "49152"))
ROS_PORT = int(os.environ.get("R1PRO_TARGET_ROS_UDP_PORT", "49153"))
MAX_PACKETS_PER_TICK = 32
FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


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
        self.sides = ("left", "right", "body")
        self.last_current_pose_send = {side: 0.0 for side in self.sides}
        self.current_pose = {side: None for side in self.sides}
        self.target_pose = {side: None for side in self.sides}
        self.fsm_state = None
        self.initial_pair_published = False
        self.pair_sequence = 0

        self.triple_publisher = self.create_publisher(Path, "/dual_target/stamped", 10)
        self.pose_subscriptions = [
            self.create_subscription(
                PoseStamped,
                f"/{side}_current_pose",
                lambda msg, arm=side: self.forward_current_pose(arm, msg),
                10,
            )
            for side in ("left", "right")
        ]
        self.pose_subscriptions.append(self.create_subscription(
            PoseStamped, "/body_current_target",
            lambda msg: self.forward_current_pose("body", msg), 10))
        self.fsm_subscription = self.create_subscription(
            Int32, "/fsm_state", self.handle_fsm_state, FSM_QOS
        )
        self.create_timer(0.01, self.receive_targets)
        self.get_logger().info(
            "21D BODY_TRACKING bridge ready; waiting for left/right/body poses and FSM=3"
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
        if side == "body" and math.sqrt(sum(value * value for value in pose[:3])) < 1.0e-6:
            # The upstream manager's constructor cache is identity at the
            # origin. It is not a measured torso_link4 pose.
            return
        self.current_pose[side] = pose
        # Before a sphere is moved, its deterministic target is its measured
        # end-effector pose.  This gives the gate a complete left/right pair.
        if self.target_pose[side] is None or not self.initial_pair_published:
            self.target_pose[side] = pose
        now = time.monotonic()
        if now - self.last_current_pose_send[side] < self.current_pose_period:
            return
        packet = json.dumps(
            {"kind": "current", "side": side, "pose": pose}, separators=(",", ":")
        ).encode("utf-8")
        self.socket.sendto(packet, self.isaac_address)
        self.last_current_pose_send[side] = now

    def handle_fsm_state(self, msg):
        previous = self.fsm_state
        self.fsm_state = msg.data
        if self.fsm_state != 3:
            self.initial_pair_published = False
        elif previous != 3:
            self.get_logger().info("FSM=3 observed; synchronized target gate is armed")

    def pair_ready(self):
        return self.fsm_state == 3 and all(
            self.target_pose[side] is not None for side in self.sides
        )

    @staticmethod
    def fill_pose_message(msg, pose, stamp):
        msg.header.stamp = stamp
        # Numeric FK/target coordinates are odom-aligned.  Retain the existing
        # controller frame label until that interface is migrated explicitly.
        msg.header.frame_id = "base_link"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pose[:3]
        (
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        ) = pose[3:]

    def publish_pair(self, reason):
        if not self.pair_ready():
            return False
        stamp = self.get_clock().now().to_msg()
        messages = []
        for side in self.sides:
            msg = PoseStamped()
            self.fill_pose_message(msg, self.target_pose[side], stamp)
            messages.append(msg)
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = "base_link"
        path.poses = messages
        self.triple_publisher.publish(path)
        self.pair_sequence += 1
        if not self.initial_pair_published:
            self.get_logger().warning(
                f"Opened synchronized three-target gate: "
                f"triple={self.pair_sequence} reason={reason}"
            )
            for side in self.sides:
                pose = self.target_pose[side]
                self.get_logger().info(
                    f"Initial {side} target: "
                    f"position=[{pose[0]:.3f}, {pose[1]:.3f}, {pose[2]:.3f}], "
                    f"quaternion_xyzw=[{pose[3]:.3f}, {pose[4]:.3f}, "
                    f"{pose[5]:.3f}, {pose[6]:.3f}]"
                )
            self.initial_pair_published = True
        return True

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
                if data.get("kind") == "target" and side in self.target_pose and pose:
                    latest[side] = pose
            except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError):
                self.get_logger().warning("Ignored malformed Isaac target packet")

        for side, pose in latest.items():
            self.target_pose[side] = pose

        if not self.initial_pair_published:
            self.publish_pair("initial-current-poses")
        elif latest:
            changed = ",".join(sorted(latest))
            self.publish_pair(f"sphere-update:{changed}")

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
