#!/usr/bin/env python3
"""Print R1 Pro steering/wheel feedback from /isaac/joint_states."""

import argparse
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


JOINTS = (
    "steer_joint1",
    "steer_joint2",
    "steer_joint3",
    "wheel_joint1",
    "wheel_joint2",
    "wheel_joint3",
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=6.0)
    parser.add_argument("--topic", default="/isaac/joint_states")
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0.0 or args.duration > 60.0:
        raise SystemExit("[FAIL] duration must be in (0, 60] seconds")

    rclpy.init(args=None)
    node = rclpy.create_node("r1pro_base_joint_monitor")
    latest = None
    received = 0

    def callback(message):
        nonlocal latest, received
        latest = message
        received += 1

    node.create_subscription(JointState, args.topic, callback, qos_profile_sensor_data)
    start = time.monotonic()
    next_print = start
    interrupted = False
    try:
        while rclpy.ok() and time.monotonic() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if latest is None or now < next_print:
                continue
            index = {name: i for i, name in enumerate(latest.name)}
            missing = [name for name in JOINTS if name not in index]
            if missing:
                print(f"[FAIL] missing joints: {missing}", flush=True)
                return 1
            values = []
            for name in JOINTS:
                i = index[name]
                position = latest.position[i] if i < len(latest.position) else float("nan")
                velocity = latest.velocity[i] if i < len(latest.velocity) else float("nan")
                values.append(f"{name}:p={position:+.3f},v={velocity:+.3f}")
            print(f"[BASE JOINTS] {' | '.join(values)}", flush=True)
            next_print = now + 0.5
    except KeyboardInterrupt:
        interrupted = True
        print("\n[INFO] Base-joint monitor stopped by user", flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if latest is None:
        print(f"[FAIL] no JointState received from {args.topic}", flush=True)
        return 1
    status = "stopped" if interrupted else "completed"
    print(f"[PASS] monitor {status}; received {received} JointState messages", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
