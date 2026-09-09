#!/usr/bin/env python3
"""Small, reversible real-Isaac smoke test through the sphere UDP ingress."""

import json
import math
import os
import socket
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32


LEFT = [f"left_joint{i}" for i in range(1, 8)]
FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ROS_PORT = int(os.environ.get("R1PRO_TARGET_ROS_UDP_PORT", "49153"))
OFFSET_M = 0.015


def pose_tuple(message):
    p, q = message.pose.position, message.pose.orientation
    return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def position_error(first, second):
    return math.sqrt(sum((first[index] - second[index]) ** 2 for index in range(3)))


class RealSphereSmoke(Node):
    def __init__(self):
        super().__init__("r1pro_real_sphere_smoke")
        self.fsm = None
        self.left_pose = None
        self.forwarded = None
        self.joints = None
        self.base = None
        self.command = (0.0, 0.0, 0.0)
        self.fsm_publisher = self.create_publisher(Int32, "/fsm_command", 10)
        self.enable_publisher = self.create_publisher(Bool, "/r1pro/sphere_enable", 10)
        self.create_subscription(
            Int32, "/fsm_state", lambda msg: setattr(self, "fsm", msg.data), FSM_QOS
        )
        self.create_subscription(
            PoseStamped,
            "/left_current_pose",
            lambda msg: setattr(self, "left_pose", pose_tuple(msg)),
            10,
        )
        self.create_subscription(
            PoseStamped,
            "/left_target/stamped",
            lambda msg: setattr(self, "forwarded", pose_tuple(msg)),
            10,
        )
        self.create_subscription(JointState, "/isaac/joint_states", self.joint_callback, 20)
        self.create_subscription(Odometry, "/r1pro/odom", self.odom_callback, 20)
        self.create_subscription(Twist, "/cmd_vel", self.command_callback, 20)

    def joint_callback(self, message):
        values = dict(zip(message.name, message.position))
        if all(name in values and math.isfinite(values[name]) for name in LEFT):
            self.joints = values

    def odom_callback(self, message):
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        values = (p.x, p.y, yaw)
        if all(math.isfinite(value) for value in values):
            self.base = values

    def command_callback(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError("non-finite base command")
        if math.hypot(*values[:2]) > 0.2005 or abs(values[2]) > 0.3005:
            raise RuntimeError(f"base command escaped watchdog limits: {values}")
        self.command = values

    def spin_until(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(description)
            rclpy.spin_once(self, timeout_sec=0.02)

    def spin_for(self, duration, callback=None):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.fsm != 3:
                raise RuntimeError(f"controller left OCS2 during smoke test (fsm={self.fsm})")
            if callback is not None:
                callback()

    @staticmethod
    def send_target(pose):
        packet = json.dumps(
            {"kind": "target", "side": "left", "pose": pose},
            separators=(",", ":"),
        ).encode("utf-8")
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            udp.sendto(packet, ("127.0.0.1", ROS_PORT))

    def send_target_reliably(self, pose):
        self.forwarded = None
        for _ in range(8):
            self.send_target(pose)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.spin_until(
            lambda: self.forwarded is not None
            and position_error(self.forwarded, pose) < 1.0e-4,
            3.0,
            "sphere bridge did not forward the requested left target",
        )

    def hold(self):
        enabled = Bool()
        enabled.data = False
        hold = Int32()
        hold.data = 2
        deadline = time.monotonic() + 5.0
        while self.fsm != 2 and time.monotonic() < deadline:
            self.enable_publisher.publish(enabled)
            self.fsm_publisher.publish(hold)
            rclpy.spin_once(self, timeout_sec=0.10)


def main():
    rclpy.init()
    node = RealSphereSmoke()
    try:
        node.spin_until(
            lambda: node.fsm == 3
            and node.left_pose is not None
            and node.joints is not None
            and node.base is not None,
            15.0,
            "missing armed OCS2/current-pose/joint/odom feedback",
        )
        origin_pose = tuple(node.left_pose)
        origin_joints = dict(node.joints)
        origin_base = tuple(node.base)
        target = (
            origin_pose[0] + OFFSET_M,
            origin_pose[1],
            origin_pose[2],
            *origin_pose[3:],
        )
        node.send_target_reliably(target)
        initial_error = position_error(node.left_pose, target)
        maxima = {"left": 0.0, "base": 0.0, "command": 0.0}

        def observe():
            maxima["left"] = max(
                maxima["left"],
                max(abs(node.joints[name] - origin_joints[name]) for name in LEFT),
            )
            maxima["base"] = max(
                maxima["base"],
                math.hypot(node.base[0] - origin_base[0], node.base[1] - origin_base[1]),
            )
            maxima["command"] = max(
                maxima["command"], math.hypot(*node.command[:2])
            )

        node.spin_for(8.0, observe)
        final_error = position_error(node.left_pose, target)
        print(
            f"[REAL-SMOKE] left target={OFFSET_M:.3f} m, "
            f"EE error={initial_error:.4f}->{final_error:.4f} m, "
            f"left max|dq|={maxima['left']:.4f} rad, "
            f"base_xy={maxima['base']:.4f} m, cmd={maxima['command']:.4f} m/s",
            flush=True,
        )
        if final_error >= 0.8 * initial_error:
            raise RuntimeError("real left-EE tracking error did not decrease by at least 20%")
        if maxima["left"] < 0.002 and maxima["base"] < 0.002:
            raise RuntimeError("no measurable real response to the 1.5 cm sphere target")

        node.send_target_reliably(origin_pose)
        node.spin_for(5.0)
        return_error = position_error(node.left_pose, origin_pose)
        print(f"[REAL-SMOKE] return error={return_error:.4f} m", flush=True)
        if return_error > 0.008:
            raise RuntimeError("left EE did not return close to the session origin")
        print("[PASS] real 1.5 cm sphere ingress and OCS2 tracking smoke test", flush=True)
    except Exception as error:
        print(f"[FAIL] {error}", flush=True)
        raise SystemExit(1)
    finally:
        node.hold()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
