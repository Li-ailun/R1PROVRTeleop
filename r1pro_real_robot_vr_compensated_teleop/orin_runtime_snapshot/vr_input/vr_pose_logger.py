#!/usr/bin/env python3

import argparse
import csv
import json
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from teleoperation_msg_ros2.msg import VrPose


def get_element(values, index):
    """Return float value if available, otherwise empty string."""
    try:
        return float(values[index])
    except (IndexError, TypeError):
        return ""


def valid_pose(position, quaternion):
    return len(position) == 3 and len(quaternion) == 4


class VrPoseLogger(Node):
    def __init__(self, output_path: str, label: str):
        super().__init__("r1pro_vr_pose_logger")

        self.output_path = output_path
        self.label = label

        os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)

        self.file = open(output_path, "w", newline="", buffering=1)
        self.writer = csv.DictWriter(
            self.file,
            fieldnames=[
                "seq",
                "label",
                "local_time_ns",
                "monotonic_ns",
                "ros_sec",
                "ros_nanosec",

                "head_valid",
                "head_px",
                "head_py",
                "head_pz",
                "head_q0",
                "head_q1",
                "head_q2",
                "head_q3",

                "left_valid",
                "left_px",
                "left_py",
                "left_pz",
                "left_q0",
                "left_q1",
                "left_q2",
                "left_q3",

                "right_valid",
                "right_px",
                "right_py",
                "right_pz",
                "right_q0",
                "right_q1",
                "right_q2",
                "right_q3",

                "left_gripper_close",
                "right_gripper_close",

                "left_disconnect_pressed",
                "right_disconnect_pressed",

                "control_mode",
                "manipulation_mode",

                "waist_right",
                "waist_left",
                "tilt_forward",
                "tilt_backward",

                "torso_up",
                "torso_down",
                "torso_forward",
                "torso_backward",

                "x_vel",
                "y_vel",
                "angular_vel",

                "power",
                "breakpoint",
                "exception",
                "need_reset_to_init",
                "engage_by_operator",
                "disengage_by_operator",

                "left_j4j6_cmd",
                "right_j4j6_cmd",
            ],
        )

        self.writer.writeheader()

        self.seq = 0

        self.valid_head_count = 0
        self.valid_left_count = 0
        self.valid_right_count = 0

        self.first_msg_monotonic = None
        self.last_msg_monotonic = None

        # Use the same subscriber-side QoS style as the existing
        # mcap_recorder_node that successfully receives /vr_pose.
        #
        # The official publisher is RELIABLE + TRANSIENT_LOCAL.
        # A BEST_EFFORT + VOLATILE subscriber is compatible with it
        # and avoids depending on transient-local history behavior.
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.subscription = self.create_subscription(
            VrPose,
            "/vr_pose",
            self.callback,
            qos,
        )

        self.get_logger().info(
            f"Logging /vr_pose -> {self.output_path}"
        )
        self.get_logger().info(
            f"Experiment label: {self.label}"
        )

    def callback(self, msg: VrPose):
        now_mono = time.monotonic()
        now_mono_ns = time.monotonic_ns()

        if self.first_msg_monotonic is None:
            self.first_msg_monotonic = now_mono

        self.last_msg_monotonic = now_mono

        head_ok = valid_pose(msg.head_position, msg.head_quaternion)
        left_ok = valid_pose(msg.left_position, msg.left_quaternion)
        right_ok = valid_pose(msg.right_position, msg.right_quaternion)

        self.valid_head_count += int(head_ok)
        self.valid_left_count += int(left_ok)
        self.valid_right_count += int(right_ok)

        row = {
            "seq": self.seq,
            "label": self.label,
            "local_time_ns": time.time_ns(),
            "monotonic_ns": now_mono_ns,
            "ros_sec": msg.header.stamp.sec,
            "ros_nanosec": msg.header.stamp.nanosec,

            "head_valid": int(head_ok),
            "head_px": get_element(msg.head_position, 0),
            "head_py": get_element(msg.head_position, 1),
            "head_pz": get_element(msg.head_position, 2),
            "head_q0": get_element(msg.head_quaternion, 0),
            "head_q1": get_element(msg.head_quaternion, 1),
            "head_q2": get_element(msg.head_quaternion, 2),
            "head_q3": get_element(msg.head_quaternion, 3),

            "left_valid": int(left_ok),
            "left_px": get_element(msg.left_position, 0),
            "left_py": get_element(msg.left_position, 1),
            "left_pz": get_element(msg.left_position, 2),
            "left_q0": get_element(msg.left_quaternion, 0),
            "left_q1": get_element(msg.left_quaternion, 1),
            "left_q2": get_element(msg.left_quaternion, 2),
            "left_q3": get_element(msg.left_quaternion, 3),

            "right_valid": int(right_ok),
            "right_px": get_element(msg.right_position, 0),
            "right_py": get_element(msg.right_position, 1),
            "right_pz": get_element(msg.right_position, 2),
            "right_q0": get_element(msg.right_quaternion, 0),
            "right_q1": get_element(msg.right_quaternion, 1),
            "right_q2": get_element(msg.right_quaternion, 2),
            "right_q3": get_element(msg.right_quaternion, 3),

            "left_gripper_close": int(msg.left_gripper_close),
            "right_gripper_close": int(msg.right_gripper_close),

            "left_disconnect_pressed": int(msg.left_disconnect_pressed),
            "right_disconnect_pressed": int(msg.right_disconnect_pressed),

            "control_mode": int(msg.control_mode),
            "manipulation_mode": int(msg.manipulation_mode),

            "waist_right": int(msg.waist_right),
            "waist_left": int(msg.waist_left),
            "tilt_forward": int(msg.tilt_forward),
            "tilt_backward": int(msg.tilt_backward),

            "torso_up": int(msg.torso_up),
            "torso_down": int(msg.torso_down),
            "torso_forward": int(msg.torso_forward),
            "torso_backward": int(msg.torso_backward),

            "x_vel": float(msg.x_vel),
            "y_vel": float(msg.y_vel),
            "angular_vel": float(msg.angular_vel),

            "power": int(msg.power),
            "breakpoint": int(msg.breakpoint),
            "exception": int(msg.exception),
            "need_reset_to_init": int(msg.need_reset_to_init),
            "engage_by_operator": int(msg.engage_by_operator),
            "disengage_by_operator": int(msg.disengage_by_operator),

            "left_j4j6_cmd": json.dumps(list(msg.left_j4j6_cmd)),
            "right_j4j6_cmd": json.dumps(list(msg.right_j4j6_cmd)),
        }

        self.writer.writerow(row)

        self.seq += 1

        if self.seq % 30 == 0:
            self.file.flush()

    def close_logger(self):
        try:
            self.file.flush()
            self.file.close()
        except Exception:
            pass

    def print_summary(self):
        print()
        print("==================================================")
        print(" VR POSE LOG SUMMARY")
        print("==================================================")
        print(f"Output:       {self.output_path}")
        print(f"Label:        {self.label}")
        print(f"Total frames: {self.seq}")

        if (
            self.first_msg_monotonic is not None
            and self.last_msg_monotonic is not None
            and self.last_msg_monotonic > self.first_msg_monotonic
        ):
            elapsed = self.last_msg_monotonic - self.first_msg_monotonic
            rate = max(self.seq - 1, 0) / elapsed

            print(f"Data span:    {elapsed:.3f} s")
            print(f"Approx rate:  {rate:.3f} Hz")

        print()
        print(
            f"Valid HMD:    {self.valid_head_count}/{self.seq}"
        )
        print(
            f"Valid LEFT:   {self.valid_left_count}/{self.seq}"
        )
        print(
            f"Valid RIGHT:  {self.valid_right_count}/{self.seq}"
        )

        if self.seq == 0:
            print()
            print("[WARNING] No /vr_pose messages were received.")

        elif (
            self.valid_head_count == 0
            or self.valid_left_count == 0
            or self.valid_right_count == 0
        ):
            print()
            print(
                "[WARNING] One or more tracked devices had no valid 6DoF pose."
            )
            print(
                "Reopen/reconnect the Quest App and verify headset/controllers."
            )

        print("==================================================")


def main():
    parser = argparse.ArgumentParser(
        description="Read-only logger for Galaxea /vr_pose."
    )

    parser.add_argument(
        "--output",
        required=True,
        help="Output CSV path.",
    )

    parser.add_argument(
        "--label",
        default="unlabeled",
        help="Experiment label stored in every row.",
    )

    parser.add_argument(
        "--duration",
        type=float,
        default=5.0,
        help="Recording duration in seconds.",
    )

    args = parser.parse_args()

    if args.duration <= 0:
        raise ValueError("--duration must be > 0")

    rclpy.init()

    node = VrPoseLogger(
        output_path=args.output,
        label=args.label,
    )

    print()
    print("[INFO] Waiting for first /vr_pose message ...")

    wait_start = time.monotonic()
    wait_timeout = 20.0

    try:
        # ----------------------------------------------------
        # Phase 1:
        # Wait for DDS discovery + first real /vr_pose frame.
        #
        # The requested experiment duration does NOT start
        # counting until the first frame has actually arrived.
        # ----------------------------------------------------
        while rclpy.ok() and node.seq == 0:
            rclpy.spin_once(node, timeout_sec=0.1)

            if time.monotonic() - wait_start >= wait_timeout:
                print()
                print(
                    f"[ERROR] No /vr_pose message received within "
                    f"{wait_timeout:.1f} s."
                )
                break

        # ----------------------------------------------------
        # Phase 2:
        # Start the experiment timer only after first frame.
        # ----------------------------------------------------
        if node.seq > 0:
            print(
                f"[INFO] First /vr_pose frame received. "
                f"Recording for {args.duration:.1f} s ..."
            )

            record_start = time.monotonic()

            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)

                if time.monotonic() - record_start >= args.duration:
                    break

    except KeyboardInterrupt:
        print("\n[INFO] Recording interrupted by user.")

    finally:
        node.close_logger()
        node.print_summary()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
