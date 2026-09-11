#!/usr/bin/env python3
"""Publish one bounded open-loop R1 Pro base test and always finish with zero."""

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist


MAX_LINEAR_MPS = 0.25
MAX_ANGULAR_RADPS = 0.50
PUBLISH_HZ = 20.0
STOP_SECONDS = 1.0


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--vx", type=float, default=0.0, help="body-frame forward velocity [m/s]")
    parser.add_argument("--vy", type=float, default=0.0, help="body-frame left velocity [m/s]")
    parser.add_argument("--omega", type=float, default=0.0, help="yaw velocity [rad/s]")
    parser.add_argument("--duration", type=float, default=2.0, help="motion duration [s]")
    parser.add_argument("--topic", default="/cmd_vel")
    return parser.parse_args()


def make_twist(vx, vy, omega):
    message = Twist()
    message.linear.x = float(vx)
    message.linear.y = float(vy)
    message.angular.z = float(omega)
    return message


def publish_for(node, publisher, message, seconds):
    deadline = time.monotonic() + seconds
    period = 1.0 / PUBLISH_HZ
    while rclpy.ok() and time.monotonic() < deadline:
        publisher.publish(message)
        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(period)


def main():
    args = parse_args()
    linear = math.hypot(args.vx, args.vy)
    if not all(math.isfinite(value) for value in (args.vx, args.vy, args.omega, args.duration)):
        raise SystemExit("[FAIL] All command values must be finite")
    if args.duration <= 0.0 or args.duration > 5.0:
        raise SystemExit("[FAIL] duration must be in (0, 5] seconds")
    if linear > MAX_LINEAR_MPS + 1.0e-9:
        raise SystemExit(f"[FAIL] planar speed {linear:.3f} exceeds {MAX_LINEAR_MPS:.3f} m/s")
    if abs(args.omega) > MAX_ANGULAR_RADPS + 1.0e-9:
        raise SystemExit(f"[FAIL] yaw speed {args.omega:.3f} exceeds {MAX_ANGULAR_RADPS:.3f} rad/s")
    if 0.0 < linear < 0.1 and abs(args.omega) < 0.1:
        raise SystemExit("[FAIL] command is inside the upstream FiveAges 0.1 deadband")

    rclpy.init(args=None)
    node = rclpy.create_node("r1pro_base_open_loop_test")
    publisher = node.create_publisher(Twist, args.topic, 10)
    zero = make_twist(0.0, 0.0, 0.0)
    command = make_twist(args.vx, args.vy, args.omega)

    try:
        wait_deadline = time.monotonic() + 5.0
        while rclpy.ok() and publisher.get_subscription_count() == 0:
            if time.monotonic() >= wait_deadline:
                raise RuntimeError(
                    f"no subscriber appeared on {args.topic}; do not move the robot"
                )
            rclpy.spin_once(node, timeout_sec=0.1)

        print(
            f"[READY] {args.topic} subscribers={publisher.get_subscription_count()} "
            f"command=(vx={args.vx:.3f}, vy={args.vy:.3f}, "
            f"omega={args.omega:.3f}) duration={args.duration:.2f}s",
            flush=True,
        )
        publish_for(node, publisher, zero, 0.25)
        publish_for(node, publisher, command, args.duration)
    except KeyboardInterrupt:
        print("\n[WARN] Interrupted; sending zero command", file=sys.stderr, flush=True)
    except RuntimeError as exc:
        print(f"[FAIL] {exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        if rclpy.ok():
            publish_for(node, publisher, zero, STOP_SECONDS)
            print("[STOP] Zero Twist published for 1.0 second", flush=True)
            node.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

