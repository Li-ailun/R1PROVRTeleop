#!/usr/bin/env python3
"""Bridge Isaac articulation-root pose UDP packets to PoseStamped and Odometry."""

import json
import math
import socket
import time
import traceback

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


UDP_PORT = 49155
MAX_PACKETS_PER_TICK = 64
VELOCITY_FILTER_ALPHA = 0.25


def normalize_quaternion(q):
    if len(q) != 4 or not all(math.isfinite(value) for value in q):
        return None
    norm = math.sqrt(sum(value * value for value in q))
    if norm < 1.0e-9:
        return None
    return tuple(value / norm for value in q)


def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quaternion_conjugate(q):
    return (-q[0], -q[1], -q[2], q[3])


def rotate_vector(q, v):
    pure = (v[0], v[1], v[2], 0.0)
    rotated = quaternion_multiply(quaternion_multiply(q, pure), quaternion_conjugate(q))
    return rotated[:3]


def yaw_from_quaternion(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class BasePoseRosBridge(Node):
    def __init__(self):
        super().__init__("r1pro_base_pose_bridge")
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("127.0.0.1", UDP_PORT))
        self.socket.setblocking(False)
        self.pose_publisher = self.create_publisher(PoseStamped, "/r1pro/base_pose", 10)
        self.odom_publisher = self.create_publisher(Odometry, "/r1pro/odom", 10)
        self.origin_pose = None
        self.previous = None
        self.filtered_twist = [0.0, 0.0, 0.0]
        self.last_packet_wall_time = None
        self.last_warning_wall_time = 0.0
        self.start_wall_time = time.monotonic()
        self.create_timer(0.005, self.receive_packets)
        self.create_timer(0.25, self.check_watchdog)
        self.get_logger().info(
            f"R1 Pro base-pose bridge ready on UDP {UDP_PORT}; "
            "publishing /r1pro/base_pose and /r1pro/odom"
        )

    @staticmethod
    def parse_packet(payload):
        data = json.loads(payload.decode("utf-8"))
        if data.get("kind") != "base_pose":
            return None
        sim_time = float(data["sim_time"])
        pose = tuple(float(value) for value in data["pose"])
        if len(pose) != 7 or not math.isfinite(sim_time):
            return None
        q = normalize_quaternion(pose[3:])
        if q is None or not all(math.isfinite(value) for value in pose[:3]):
            return None
        return sim_time, pose[:3] + q

    @staticmethod
    def stamp_from_seconds(seconds, stamp):
        safe_seconds = max(0.0, seconds)
        stamp.sec = int(safe_seconds)
        stamp.nanosec = int((safe_seconds - stamp.sec) * 1.0e9)

    def reset_origin(self, sim_time, pose):
        self.origin_pose = pose
        self.previous = (sim_time, (0.0, 0.0, 0.0), 0.0)
        self.filtered_twist = [0.0, 0.0, 0.0]
        self.get_logger().info(
            "Odometry origin initialized at world pose "
            f"x={pose[0]:.4f}, y={pose[1]:.4f}, z={pose[2]:.4f}, "
            f"yaw={yaw_from_quaternion(pose[3:]):.4f}"
        )

    def relative_pose(self, pose):
        origin_position = self.origin_pose[:3]
        origin_q = self.origin_pose[3:]
        position_delta = tuple(pose[i] - origin_position[i] for i in range(3))
        relative_position = rotate_vector(quaternion_conjugate(origin_q), position_delta)
        relative_q = normalize_quaternion(
            quaternion_multiply(quaternion_conjugate(origin_q), pose[3:])
        )
        return relative_position, relative_q

    def calculate_twist(self, sim_time, position, yaw):
        if self.previous is None:
            self.previous = (sim_time, position, yaw)
            return tuple(self.filtered_twist)
        previous_time, previous_position, previous_yaw = self.previous
        dt = sim_time - previous_time
        self.previous = (sim_time, position, yaw)
        if dt <= 1.0e-4 or dt > 0.5:
            self.filtered_twist = [0.0, 0.0, 0.0]
            return tuple(self.filtered_twist)
        vx_odom = (position[0] - previous_position[0]) / dt
        vy_odom = (position[1] - previous_position[1]) / dt
        # Odometry twist is expressed in child_frame_id (base_link).
        c, s = math.cos(yaw), math.sin(yaw)
        raw = (
            c * vx_odom + s * vy_odom,
            -s * vx_odom + c * vy_odom,
            wrap_angle(yaw - previous_yaw) / dt,
        )
        alpha = VELOCITY_FILTER_ALPHA
        self.filtered_twist = [
            alpha * raw[i] + (1.0 - alpha) * self.filtered_twist[i]
            for i in range(3)
        ]
        return tuple(self.filtered_twist)

    def publish_pose(self, sim_time, pose):
        if self.origin_pose is None:
            self.reset_origin(sim_time, pose)
        elif self.previous is not None and sim_time + 1.0e-6 < self.previous[0]:
            self.get_logger().warning("Simulation time moved backwards; resetting odometry origin")
            self.reset_origin(sim_time, pose)

        relative_position, relative_q = self.relative_pose(pose)
        relative_yaw = yaw_from_quaternion(relative_q)
        vx, vy, omega = self.calculate_twist(sim_time, relative_position, relative_yaw)

        pose_msg = PoseStamped()
        self.stamp_from_seconds(sim_time, pose_msg.header.stamp)
        pose_msg.header.frame_id = "world"
        pose_msg.pose.position.x, pose_msg.pose.position.y, pose_msg.pose.position.z = pose[:3]
        (
            pose_msg.pose.orientation.x,
            pose_msg.pose.orientation.y,
            pose_msg.pose.orientation.z,
            pose_msg.pose.orientation.w,
        ) = pose[3:]
        self.pose_publisher.publish(pose_msg)

        odom = Odometry()
        self.stamp_from_seconds(sim_time, odom.header.stamp)
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = relative_position
        (
            odom.pose.pose.orientation.x,
            odom.pose.pose.orientation.y,
            odom.pose.pose.orientation.z,
            odom.pose.pose.orientation.w,
        ) = relative_q
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = omega
        # x/y/yaw are measured from simulator truth; unused 3D axes remain uncertain.
        for index in (0, 7):
            odom.pose.covariance[index] = 1.0e-6
            odom.twist.covariance[index] = 1.0e-4
        odom.pose.covariance[35] = 1.0e-5
        odom.twist.covariance[35] = 1.0e-3
        for index in (14, 21, 28):
            odom.pose.covariance[index] = 1.0e6
            odom.twist.covariance[index] = 1.0e6
        self.odom_publisher.publish(odom)

    def receive_packets(self):
        latest = None
        for _ in range(MAX_PACKETS_PER_TICK):
            try:
                payload, _ = self.socket.recvfrom(4096)
            except BlockingIOError:
                break
            try:
                packet = self.parse_packet(payload)
                if packet is not None:
                    latest = packet
            except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError):
                self.get_logger().warning("Ignored malformed Isaac base-pose packet")
        if latest is not None:
            self.last_packet_wall_time = time.monotonic()
            self.publish_pose(*latest)

    def check_watchdog(self):
        now = time.monotonic()
        if self.last_packet_wall_time is None:
            age = now - self.start_wall_time
        else:
            age = now - self.last_packet_wall_time
        if age > 1.0 and now - self.last_warning_wall_time > 2.0:
            self.get_logger().warning("No Isaac base-pose packet received for more than 1 second")
            self.last_warning_wall_time = now

    def destroy_node(self):
        self.socket.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = BasePoseRosBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        # rclpy's SIGTERM handler can invalidate the context while spin() is
        # blocked. That is a normal launcher shutdown, not a bridge failure.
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
