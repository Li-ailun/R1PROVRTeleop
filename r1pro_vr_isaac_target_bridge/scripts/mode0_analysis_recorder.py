#!/usr/bin/env python3
"""Record the simulation VR-to-OCS2 chain to CSV only in control mode 0."""

import argparse
import json
import math
import sys
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32, String

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))
from mode0_event_writer import Mode0EventWriter


MODEL_JOINT_NAMES = (
    tuple(f"torso_joint{i}" for i in range(1, 5))
    + tuple(f"left_joint{i}" for i in range(1, 8))
    + tuple(f"right_joint{i}" for i in range(1, 8))
)
POSE_FIELDS = ("px", "py", "pz", "qx", "qy", "qz", "qw")
TWIST_FIELDS = ("vx", "vy", "vz", "wx", "wy", "wz")


def quaternion_yaw(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z
               + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y
                     + quaternion.z * quaternion.z))


def pose_values(message):
    pose = message.pose if isinstance(message, PoseStamped) else message
    return (pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y, pose.orientation.z,
            pose.orientation.w)


class Mode0AnalysisRecorder(Node):
    """Snapshot the latest simulation analysis signals on each /cmd_vel frame."""

    def __init__(self, output_dir, zero_settle_sec=0.5):
        super().__init__("r1pro_sim_mode0_analysis_recorder")
        self.latest = {}
        self.control_mode = None
        self.vr_frame = None
        self.sample_index = 0
        self.fieldnames = self.make_fieldnames()
        self.events = Mode0EventWriter(
            output_dir, self.fieldnames, zero_settle_sec=zero_settle_sec)

        self.create_subscription(
            Int32, "/r1pro/sim/vr_control_mode", self.mode_cb, 10)
        self.create_subscription(
            String, "/r1pro/sim/vr_frame_json", self.vr_frame_cb, 10)
        self.create_subscription(
            String, "/r1pro/sim/body_gate_state",
            lambda message: self.store("body_gate", message), 10)
        for name in ("left", "right", "body"):
            self.create_subscription(
                Pose, f"/{name}_target",
                lambda message, key=f"{name}_target": self.store(key, message),
                10)
            self.create_subscription(
                PoseStamped, f"/{name}_current_pose",
                lambda message, key=f"{name}_current": self.store(key, message),
                10)
        self.create_subscription(
            Odometry, "/r1pro/odom",
            lambda message: self.store("odom", message), 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_cb, 10)
        self.create_subscription(
            JointState, "/isaac/joint_command",
            lambda message: self.store("joint_command", message), 10)
        self.create_subscription(
            JointState, "/isaac/joint_states",
            lambda message: self.store("joint_measured", message), 10)
        self.create_subscription(
            Int32, "/fsm_state", lambda message: self.store("fsm", message), 10)
        self.get_logger().info(
            f"Simulation mode-0 event recording enabled: {self.events.output_dir}; "
            f"zero settle={float(zero_settle_sec):.3f}s")

    @staticmethod
    def make_fieldnames():
        fields = ["sample_index", "wall_time_sec", "monotonic_sec",
                  "control_mode", "fsm_state", "body_gate_state",
                  "vr_x_vel", "vr_y_vel", "vr_angular_vel"]
        for prefix in ("vr_head", "vr_left", "vr_right", "left_target",
                       "right_target", "body_target", "left_current",
                       "right_current", "body_current"):
            fields.extend(f"{prefix}_{suffix}" for suffix in POSE_FIELDS)
        fields.extend(("odom_x", "odom_y", "odom_z", "odom_yaw",
                       "odom_vx", "odom_vy", "odom_wz"))
        fields.extend(f"cmd_vel_{suffix}" for suffix in TWIST_FIELDS)
        fields.extend(f"joint_command_{name}" for name in MODEL_JOINT_NAMES)
        fields.extend(f"joint_measured_{name}" for name in MODEL_JOINT_NAMES)
        for key in ("vr_frame", "left_target", "right_target", "body_target",
                    "left_current", "right_current", "body_current", "odom",
                    "cmd_vel", "joint_command", "joint_measured",
                    "body_gate", "fsm"):
            fields.append(f"age_{key}_sec")
        return fields

    def store(self, key, message):
        self.latest[key] = (message, time.monotonic())

    def mode_cb(self, message):
        self.control_mode = int(message.data)

    def vr_frame_cb(self, message):
        try:
            frame = json.loads(message.data)
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        self.vr_frame = frame
        self.latest["vr_frame"] = (frame, time.monotonic())
        if "control_mode" in frame:
            self.control_mode = int(frame["control_mode"])
        self.events.observe(
            self.control_mode, float(frame.get("x_vel", 0.0)),
            time.monotonic())

    def cmd_vel_cb(self, message):
        self.store("cmd_vel", message)
        if self.control_mode != 0:
            return
        self.write_row()

    @staticmethod
    def add_values(row, prefix, suffixes, values):
        if values is None or len(values) != len(suffixes):
            return
        for suffix, value in zip(suffixes, values):
            row[f"{prefix}_{suffix}"] = value

    def add_pose(self, row, prefix, message):
        if message is not None:
            self.add_values(row, prefix, POSE_FIELDS, pose_values(message))

    @staticmethod
    def add_joints(row, prefix, message):
        if message is None:
            return
        positions = dict(zip(message.name, message.position))
        for name in MODEL_JOINT_NAMES:
            if name in positions:
                row[f"{prefix}_{name}"] = positions[name]

    def message(self, key):
        value = self.latest.get(key)
        return None if value is None else value[0]

    def write_row(self):
        now_monotonic = time.monotonic()
        row = {name: "" for name in self.fieldnames}
        row.update({"sample_index": self.sample_index,
                    "wall_time_sec": time.time(),
                    "monotonic_sec": now_monotonic,
                    "control_mode": self.control_mode})
        self.sample_index += 1

        fsm = self.message("fsm")
        gate = self.message("body_gate")
        row["fsm_state"] = "" if fsm is None else fsm.data
        row["body_gate_state"] = "" if gate is None else gate.data

        frame = self.vr_frame or {}
        row["vr_x_vel"] = frame.get("x_vel", "")
        row["vr_y_vel"] = frame.get("y_vel", "")
        row["vr_angular_vel"] = frame.get("angular_vel", "")
        poses = frame.get("poses", {})
        for side, prefix in (("body", "vr_head"), ("left", "vr_left"),
                             ("right", "vr_right")):
            value = poses.get(side)
            if isinstance(value, list) and len(value) == 2:
                self.add_values(row, prefix, POSE_FIELDS,
                                tuple(value[0]) + tuple(value[1]))

        for key in ("left_target", "right_target", "body_target",
                    "left_current", "right_current", "body_current"):
            self.add_pose(row, key, self.message(key))

        odom = self.message("odom")
        if odom is not None:
            row.update({"odom_x": odom.pose.pose.position.x,
                        "odom_y": odom.pose.pose.position.y,
                        "odom_z": odom.pose.pose.position.z,
                        "odom_yaw": quaternion_yaw(odom.pose.pose.orientation),
                        "odom_vx": odom.twist.twist.linear.x,
                        "odom_vy": odom.twist.twist.linear.y,
                        "odom_wz": odom.twist.twist.angular.z})
        command = self.message("cmd_vel")
        if command is not None:
            self.add_values(
                row, "cmd_vel", TWIST_FIELDS,
                (command.linear.x, command.linear.y, command.linear.z,
                 command.angular.x, command.angular.y, command.angular.z))
        self.add_joints(row, "joint_command", self.message("joint_command"))
        self.add_joints(row, "joint_measured", self.message("joint_measured"))

        for key, (_, stamp) in self.latest.items():
            age_name = f"age_{key}_sec"
            if age_name in row:
                row[age_name] = now_monotonic - stamp
        self.events.write(row)

    def destroy_node(self):
        try:
            self.events.close(time.monotonic())
        finally:
            super().destroy_node()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--zero-settle-sec", type=float, default=0.5)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Mode0AnalysisRecorder(args.output_dir, args.zero_settle_sec)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
