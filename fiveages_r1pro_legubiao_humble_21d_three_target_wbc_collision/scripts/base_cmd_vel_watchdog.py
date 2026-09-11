#!/usr/bin/env python3
"""Relay finite OCS2 base commands unchanged; publish zero only on disconnect."""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class BaseCommandWatchdog(Node):
    def __init__(self, args):
        super().__init__("r1pro_base_cmd_vel_watchdog")
        self.args = args
        self.last_arrival = None
        self.command = Twist()
        self.stale = True
        self.publisher = self.create_publisher(Twist, args.output_topic, 10)
        self.subscription = self.create_subscription(
            Twist, args.input_topic, self.command_callback, 10
        )
        self.timer = self.create_timer(1.0 / args.rate, self.timer_callback)
        self.get_logger().info(
            f"watchdog relay {args.input_topic} -> {args.output_topic}; "
            f"timeout={args.timeout:.3f}s, rate={args.rate:.1f}Hz"
        )

    def command_callback(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(value) for value in values):
            self.get_logger().error("rejected non-finite base command")
            self.last_arrival = None
            self.command = Twist()
            return

        command = Twist()
        # Live commands are relayed exactly as produced by OCS2.  Dynamic and
        # velocity bounds belong to the optimizer, not this transport layer.
        command.linear.x = message.linear.x
        command.linear.y = message.linear.y
        command.angular.z = message.angular.z
        self.command = command
        self.last_arrival = time.monotonic()

    def timer_callback(self):
        fresh = (
            self.last_arrival is not None
            and time.monotonic() - self.last_arrival <= self.args.timeout
        )
        if not fresh:
            if not self.stale and self.last_arrival is not None:
                self.get_logger().error("raw OCS2 base command timed out; forcing zero")
            self.stale = True
            self.publisher.publish(Twist())
            return
        self.stale = False
        self.publisher.publish(self.command)

    def publish_shutdown_zero(self):
        if not rclpy.ok(context=self.context):
            return
        zero = Twist()
        for _ in range(5):
            if not rclpy.ok(context=self.context):
                break
            try:
                self.publisher.publish(zero)
                rclpy.spin_once(self, timeout_sec=0.02)
            except ExternalShutdownException:
                break


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input-topic", default="/r1pro/ocs2_cmd_vel")
    parser.add_argument("--output-topic", default="/cmd_vel")
    parser.add_argument("--timeout", type=float, default=0.20)
    parser.add_argument("--rate", type=float, default=50.0)
    args = parser.parse_args()
    if args.timeout <= 0.0 or args.rate <= 0.0:
        parser.error("timeout and rate must be positive")
    return args


def main():
    args = parse_args()
    rclpy.init()
    node = BaseCommandWatchdog(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Humble can surface an RCLError instead of ExternalShutdownException
        # when SIGTERM invalidates the context while the executor is creating
        # its next wait set. Preserve genuine runtime failures.
        if rclpy.ok(context=node.context):
            raise
    finally:
        node.publish_shutdown_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
