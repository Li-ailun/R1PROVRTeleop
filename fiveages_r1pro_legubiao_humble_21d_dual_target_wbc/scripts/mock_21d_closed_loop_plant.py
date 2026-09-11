#!/usr/bin/env python3
"""Ideal planar-base plant and joint-state alias for isolated 21D tests."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


class IdealPlant(Node):
    def __init__(self):
        super().__init__("r1pro_mock_closed_loop_plant")
        self.pose = [0.0, 0.0, 0.0]
        self.command = [0.0, 0.0, 0.0]
        self.publish_odometry = True
        self.last_update = time.monotonic()
        self.odom_publisher = self.create_publisher(Odometry, "/r1pro/odom", 20)
        self.isaac_joint_publisher = self.create_publisher(
            JointState, "/isaac/joint_states", 20
        )
        self.create_subscription(Twist, "/cmd_vel", self.command_callback, 20)
        self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 20
        )
        self.create_subscription(
            Bool,
            "/r1pro/test_drop_odom",
            lambda message: setattr(self, "publish_odometry", not message.data),
            10,
        )
        self.create_timer(0.01, self.update)

    def command_callback(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        if all(math.isfinite(value) for value in values):
            self.command[:] = values
        else:
            self.command[:] = (0.0, 0.0, 0.0)

    def joint_state_callback(self, message):
        # The real Isaac runtime publishes this alias. Recreate it so the same
        # safety/monitor code is exercised with ros2_control mock hardware.
        self.isaac_joint_publisher.publish(message)

    def update(self):
        now = time.monotonic()
        dt = min(max(now - self.last_update, 0.0), 0.05)
        self.last_update = now
        vx, vy, omega = self.command
        yaw = self.pose[2]
        self.pose[0] += (math.cos(yaw) * vx - math.sin(yaw) * vy) * dt
        self.pose[1] += (math.sin(yaw) * vx + math.cos(yaw) * vy) * dt
        self.pose[2] += omega * dt

        message = Odometry()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "odom"
        message.child_frame_id = "base_link"
        message.pose.pose.position.x = self.pose[0]
        message.pose.pose.position.y = self.pose[1]
        message.pose.pose.orientation.z = math.sin(0.5 * self.pose[2])
        message.pose.pose.orientation.w = math.cos(0.5 * self.pose[2])
        message.twist.twist.linear.x = vx
        message.twist.twist.linear.y = vy
        message.twist.twist.angular.z = omega
        if self.publish_odometry:
            self.odom_publisher.publish(message)


def main():
    rclpy.init()
    node = IdealPlant()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
