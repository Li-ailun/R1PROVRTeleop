"""Record platform and OCS2 signals to CSV only while VR control_mode is zero."""

import math
import time

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32, String
from teleoperation_msg_ros2.msg import VrPose

from .core import MODEL_JOINT_NAMES
from .mode0_event_writer import Mode0EventWriter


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


def twist_values(message):
    twist = message.twist if isinstance(message, TwistStamped) else message
    return (twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z)


class Mode0AnalysisRecorder(Node):
    """Snapshot latest analysis signals on each mode-0 /cmd_vel frame."""

    def __init__(self):
        super().__init__("r1pro_mode0_analysis_recorder")
        self.declare_parameter("output_dir", "")
        self.declare_parameter("zero_settle_sec", 0.5)
        output_dir = str(self.get_parameter("output_dir").value).strip()
        if not output_dir:
            raise ValueError("output_dir parameter must not be empty")
        zero_settle_sec = float(self.get_parameter("zero_settle_sec").value)
        self.latest = {}
        self.control_mode = None
        self.sample_index = 0
        self.fieldnames = self.make_fieldnames()
        self.events = Mode0EventWriter(
            output_dir, self.fieldnames, zero_settle_sec=zero_settle_sec)

        self.create_subscription(VrPose, "/vr_pose", self.vr_cb, 10)
        for name in ("left", "right", "body"):
            self.create_subscription(
                Pose, f"/{name}_target",
                lambda message, key=f"{name}_target": self.store(key, message), 10)
            self.create_subscription(
                PoseStamped, f"/{name}_current_pose",
                lambda message, key=f"{name}_current": self.store(key, message), 10)
        self.create_subscription(
            Odometry, "/r1pro/real/odom",
            lambda message: self.store("odom", message), 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_cb, 10)
        self.create_subscription(
            TwistStamped, "/motion_target/target_speed_chassis",
            lambda message: self.store("robot_base", message), 10)
        self.create_subscription(
            JointState, "/isaac/joint_command",
            lambda message: self.store("joint_command", message), 10)
        self.create_subscription(
            JointState, "/r1pro/real/joint_states",
            lambda message: self.store("joint_measured", message), 10)
        self.create_subscription(
            String, "/r1pro/real/body_gate_state",
            lambda message: self.store("body_gate", message), 10)
        self.create_subscription(
            String, "/r1pro/real/base_motion_state",
            lambda message: self.store("base_motion", message), 10)
        self.create_subscription(
            Int32, "/fsm_state",
            lambda message: self.store("fsm", message), 10)
        self.get_logger().info(
            f"Mode-0 event recording enabled: {self.events.output_dir}; "
            f"zero settle={zero_settle_sec:.3f}s")

    @staticmethod
    def make_fieldnames():
        fields = ["sample_index", "wall_time_sec", "monotonic_sec",
                  "control_mode", "fsm_state", "body_gate_state",
                  "base_motion_state", "vr_x_vel", "vr_y_vel",
                  "vr_angular_vel"]
        for prefix in ("vr_head", "vr_left", "vr_right", "left_target",
                       "right_target", "body_target", "left_current",
                       "right_current", "body_current"):
            fields.extend(f"{prefix}_{suffix}" for suffix in POSE_FIELDS)
        fields.extend(("odom_x", "odom_y", "odom_z", "odom_yaw",
                       "odom_vx", "odom_vy", "odom_wz"))
        for prefix in ("cmd_vel", "robot_base"):
            fields.extend(f"{prefix}_{suffix}" for suffix in TWIST_FIELDS)
        fields.extend(f"joint_command_{name}" for name in MODEL_JOINT_NAMES)
        fields.extend(f"joint_measured_{name}" for name in MODEL_JOINT_NAMES)
        for key in ("vr", "left_target", "right_target", "body_target",
                    "left_current", "right_current", "body_current", "odom",
                    "cmd_vel", "robot_base", "joint_command",
                    "joint_measured", "body_gate", "base_motion", "fsm"):
            fields.append(f"age_{key}_sec")
        return fields

    def store(self, key, message):
        self.latest[key] = (message, time.monotonic())

    def vr_cb(self, message):
        self.control_mode = int(message.control_mode)
        self.store("vr", message)
        self.events.observe(
            self.control_mode, float(message.x_vel), time.monotonic())

    def cmd_vel_cb(self, message):
        self.store("cmd_vel", message)
        if self.control_mode != 0:
            return
        self.write_row()

    def add_pose(self, row, prefix, message):
        if message is None:
            return
        for suffix, value in zip(POSE_FIELDS, pose_values(message)):
            row[f"{prefix}_{suffix}"] = value

    @staticmethod
    def add_vr_pose(row, prefix, position, quaternion):
        values = tuple(position) + tuple(quaternion)
        if len(values) != 7:
            return
        for suffix, value in zip(POSE_FIELDS, values):
            row[f"{prefix}_{suffix}"] = value

    def add_twist(self, row, prefix, message):
        if message is None:
            return
        for suffix, value in zip(TWIST_FIELDS, twist_values(message)):
            row[f"{prefix}_{suffix}"] = value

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
        motion = self.message("base_motion")
        row["fsm_state"] = "" if fsm is None else fsm.data
        row["body_gate_state"] = "" if gate is None else gate.data
        row["base_motion_state"] = "" if motion is None else motion.data

        vr = self.message("vr")
        if vr is not None:
            row.update({"vr_x_vel": vr.x_vel,
                        "vr_y_vel": vr.y_vel,
                        "vr_angular_vel": vr.angular_vel})
            self.add_vr_pose(row, "vr_head", vr.head_position, vr.head_quaternion)
            self.add_vr_pose(row, "vr_left", vr.left_position, vr.left_quaternion)
            self.add_vr_pose(row, "vr_right", vr.right_position, vr.right_quaternion)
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
        for key in ("cmd_vel", "robot_base"):
            self.add_twist(row, key, self.message(key))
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
    rclpy.init()
    node = Mode0AnalysisRecorder()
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
