#!/usr/bin/env python3
"""Display planar R1 Pro odometry for M3 validation."""

import argparse
import math
import time

import rclpy
from nav_msgs.msg import Odometry


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--topic", default="/r1pro/odom")
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0.0 or args.duration > 300.0:
        raise SystemExit("[FAIL] duration must be in (0, 300] seconds")

    rclpy.init(args=None)
    node = rclpy.create_node("r1pro_base_odom_monitor")
    latest = None
    received = 0

    def callback(message):
        nonlocal latest, received
        latest = message
        received += 1

    node.create_subscription(Odometry, args.topic, callback, 10)
    start = time.monotonic()
    next_print = start
    interrupted = False
    try:
        while rclpy.ok() and time.monotonic() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if latest is None or now < next_print:
                continue
            p = latest.pose.pose.position
            q = latest.pose.pose.orientation
            t = latest.twist.twist
            print(
                "[ODOM] "
                f"t={latest.header.stamp.sec + latest.header.stamp.nanosec * 1e-9:.3f} "
                f"x={p.x:+.4f} y={p.y:+.4f} yaw={yaw_from_quaternion(q):+.4f} "
                f"| vx={t.linear.x:+.4f} vy={t.linear.y:+.4f} "
                f"omega={t.angular.z:+.4f}",
                flush=True,
            )
            next_print = now + 0.2
    except KeyboardInterrupt:
        interrupted = True
        print("\n[INFO] Odometry monitor stopped by user", flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if latest is None:
        print(f"[FAIL] no Odometry received from {args.topic}", flush=True)
        return 1
    status = "stopped" if interrupted else "completed"
    print(f"[PASS] monitor {status}; received {received} Odometry messages", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

