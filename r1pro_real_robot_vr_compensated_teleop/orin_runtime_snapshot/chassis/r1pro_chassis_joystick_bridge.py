#!/usr/bin/env python3

import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import TwistStamped
from teleoperation_msg_ros2.msg import VrPose


class ChassisJoystickBridge(Node):

    def __init__(self):
        super().__init__('r1pro_chassis_joystick_bridge')

        # Quest [-1, 1] -> chassis physical speed
        self.max_vx = 0.30       # m/s
        self.max_vy = 0.30       # m/s
        self.max_wz = 0.60       # rad/s

        self.deadzone = 0.05
        self.timeout = 0.30

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_vr_time = None

        qos_vr = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        qos_cmd = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.sub = self.create_subscription(
            VrPose,
            '/vr_pose',
            self.vr_callback,
            qos_vr
        )

        self.pub = self.create_publisher(
            TwistStamped,
            '/motion_target/target_speed_chassis',
            qos_cmd
        )

        self.timer = self.create_timer(
            1.0 / 30.0,
            self.timer_callback
        )

        self.get_logger().info(
            'Quest chassis bridge started: '
            '/vr_pose -> /motion_target/target_speed_chassis'
        )

    def dz(self, x):
        x = float(x)
        return 0.0 if abs(x) < self.deadzone else x

    def vr_callback(self, msg):
        x = self.dz(msg.x_vel)
        y = self.dz(msg.y_vel)
        w = self.dz(msg.angular_vel)

        self.vx = x * self.max_vx
        self.vy = y * self.max_vy
        self.wz = w * self.max_wz

        self.last_vr_time = time.monotonic()

    def publish_zero(self):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(cmd)

    def timer_callback(self):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()

        if (
            self.last_vr_time is None or
            time.monotonic() - self.last_vr_time > self.timeout
        ):
            cmd.twist.linear.x = 0.0
            cmd.twist.linear.y = 0.0
            cmd.twist.angular.z = 0.0
        else:
            cmd.twist.linear.x = self.vx
            cmd.twist.linear.y = self.vy
            cmd.twist.angular.z = self.wz

        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = ChassisJoystickBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Ctrl+C 时连续发送几帧零速度
        for _ in range(10):
            try:
                node.publish_zero()
                time.sleep(0.02)
            except Exception:
                pass

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
