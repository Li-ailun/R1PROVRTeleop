#!/usr/bin/env python3
"""Monitor and summarize base, torso and dual-arm participation in sphere tests."""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32


TORSO = [f"torso_joint{i}" for i in range(1, 5)]
LEFT = [f"left_joint{i}" for i in range(1, 8)]
RIGHT = [f"right_joint{i}" for i in range(1, 8)]
FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def pose_tuple(message):
    p, q = message.pose.position, message.pose.orientation
    return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def bare_pose_tuple(message):
    p, q = message.position, message.orientation
    return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)


class WholeBodyMonitor(Node):
    def __init__(self, duration):
        super().__init__("r1pro_21d_sphere_monitor")
        self.duration = duration
        self.started = time.monotonic()
        self.last_print = 0.0
        self.initial_joints = None
        self.joints = {}
        self.initial_base = None
        self.base = None
        self.cmd = (0.0, 0.0, 0.0)
        self.fsm = None
        self.current = {"left": None, "right": None, "body": None}
        self.target = {"left": None, "right": None, "body": None}
        self.tracking_samples = {"left": 0, "right": 0, "body": 0}
        self.maxima = {
            "base_xy": 0.0,
            "base_yaw": 0.0,
            "torso": 0.0,
            "torso_joints": [0.0] * 4,
            "torso_joint2_min": float("inf"),
            "torso_joint2_max": float("-inf"),
            "torso_joint3_min": float("inf"),
            "torso_joint3_max": float("-inf"),
            "left": 0.0,
            "right": 0.0,
            "left_joints": [0.0] * 7,
            "right_joints": [0.0] * 7,
            "left_position_error": 0.0,
            "left_rotation_error": 0.0,
            "right_position_error": 0.0,
            "right_rotation_error": 0.0,
            "body_position_error": 0.0,
            "body_rotation_error": 0.0,
        }
        self.create_subscription(JointState, "/isaac/joint_states", self.joint_callback, 20)
        self.create_subscription(Odometry, "/r1pro/odom", self.odom_callback, 20)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_callback, 20)
        self.fsm_subscription = self.create_subscription(
            Int32, "/fsm_state", lambda msg: setattr(self, "fsm", msg.data), FSM_QOS
        )
        self.pose_subscriptions = []
        for side in ("left", "right"):
            self.pose_subscriptions.append(self.create_subscription(
                PoseStamped,
                f"/{side}_current_pose",
                lambda msg, arm=side: self.current.__setitem__(arm, pose_tuple(msg)),
                10,
            ))
            self.pose_subscriptions.append(self.create_subscription(
                PoseStamped,
                f"/{side}_target/stamped",
                lambda msg, arm=side: self.target.__setitem__(arm, pose_tuple(msg)),
                10,
            ))
            self.pose_subscriptions.append(self.create_subscription(
                Pose,
                f"/{side}_target",
                lambda msg, arm=side: self.target.__setitem__(arm, bare_pose_tuple(msg)),
                10,
            ))
        self.pose_subscriptions.append(self.create_subscription(
            PoseStamped,
            "/body_current_pose",
            lambda msg: self.current.__setitem__("body", pose_tuple(msg)),
            10,
        ))
        self.pose_subscriptions.append(self.create_subscription(
            PoseStamped,
            "/body_current_target",
            lambda msg: self.target.__setitem__("body", pose_tuple(msg)),
            10,
        ))
        self.pose_subscriptions.append(self.create_subscription(
            Pose,
            "/body_target",
            lambda msg: self.target.__setitem__("body", bare_pose_tuple(msg)),
            10,
        ))
        self.pose_subscriptions.append(self.create_subscription(
            Path,
            "/dual_target/stamped",
            self.triple_target_callback,
            10,
        ))
        self.create_timer(0.2, self.tick)

    def triple_target_callback(self, message):
        if len(message.poses) < 3:
            self.get_logger().warning(
                f"ignored /dual_target/stamped with {len(message.poses)} poses; expected left/right/body"
            )
            return
        for side, pose_message in zip(("left", "right", "body"), message.poses[:3]):
            self.target[side] = pose_tuple(pose_message)

    def joint_callback(self, message):
        values = dict(zip(message.name, message.position))
        if not all(math.isfinite(value) for value in values.values()):
            self.get_logger().error("non-finite joint state observed")
            return
        self.joints = values
        if self.initial_joints is None and all(name in values for name in TORSO + LEFT + RIGHT):
            self.initial_joints = dict(values)

    def odom_callback(self, message):
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        odom_values = (p.x, p.y, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(value) for value in odom_values):
            self.get_logger().error("non-finite odometry observed")
            return
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.base = (p.x, p.y, yaw)
        if self.initial_base is None:
            self.initial_base = self.base

    def cmd_callback(self, message):
        self.cmd = (message.linear.x, message.linear.y, message.angular.z)

    def group_delta(self, names):
        if self.initial_joints is None or not all(name in self.joints for name in names):
            return 0.0
        return max(abs(self.joints[name] - self.initial_joints[name]) for name in names)

    def joint_deltas(self, names):
        if self.initial_joints is None or not all(name in self.joints for name in names):
            return [0.0] * len(names)
        return [self.joints[name] - self.initial_joints[name] for name in names]

    def joint_positions(self, names):
        if not all(name in self.joints for name in names):
            return [0.0] * len(names)
        return [self.joints[name] for name in names]

    def tracking_error(self, side):
        if self.current[side] is None or self.target[side] is None:
            return None
        position_error = math.sqrt(
            sum((self.current[side][i] - self.target[side][i]) ** 2 for i in range(3))
        )
        current_q = self.current[side][3:]
        target_q = self.target[side][3:]
        current_norm = math.sqrt(sum(value * value for value in current_q))
        target_norm = math.sqrt(sum(value * value for value in target_q))
        if current_norm < 1.0e-9 or target_norm < 1.0e-9:
            return position_error, None
        dot = sum(a * b for a, b in zip(current_q, target_q)) / (current_norm * target_norm)
        angle_error = 2.0 * math.acos(max(0.0, min(1.0, abs(dot))))
        return position_error, math.degrees(angle_error)

    def tick(self):
        now = time.monotonic()
        if self.base is not None and self.initial_base is not None:
            dx = self.base[0] - self.initial_base[0]
            dy = self.base[1] - self.initial_base[1]
            dyaw = math.atan2(
                math.sin(self.base[2] - self.initial_base[2]),
                math.cos(self.base[2] - self.initial_base[2]),
            )
            base_xy = math.hypot(dx, dy)
            base_yaw = abs(dyaw)
        else:
            dx = dy = dyaw = base_xy = base_yaw = 0.0
        torso_dq = self.joint_deltas(TORSO)
        torso_q = self.joint_positions(TORSO)
        torso = max(abs(value) for value in torso_dq)
        left_dq = self.joint_deltas(LEFT)
        right_dq = self.joint_deltas(RIGHT)
        left = max(abs(value) for value in left_dq)
        right = max(abs(value) for value in right_dq)
        self.maxima["base_xy"] = max(self.maxima["base_xy"], base_xy)
        self.maxima["base_yaw"] = max(self.maxima["base_yaw"], base_yaw)
        self.maxima["torso"] = max(self.maxima["torso"], torso)
        self.maxima["torso_joints"] = [
            max(old, abs(value))
            for old, value in zip(self.maxima["torso_joints"], torso_dq)
        ]
        self.maxima["torso_joint2_min"] = min(
            self.maxima["torso_joint2_min"], torso_q[1]
        )
        self.maxima["torso_joint2_max"] = max(
            self.maxima["torso_joint2_max"], torso_q[1]
        )
        self.maxima["torso_joint3_min"] = min(
            self.maxima["torso_joint3_min"], torso_q[2]
        )
        self.maxima["torso_joint3_max"] = max(
            self.maxima["torso_joint3_max"], torso_q[2]
        )
        self.maxima["left"] = max(self.maxima["left"], left)
        self.maxima["right"] = max(self.maxima["right"], right)
        self.maxima["left_joints"] = [
            max(old, abs(value))
            for old, value in zip(self.maxima["left_joints"], left_dq)
        ]
        self.maxima["right_joints"] = [
            max(old, abs(value))
            for old, value in zip(self.maxima["right_joints"], right_dq)
        ]
        if now - self.last_print >= 1.0:
            errors = []
            for side in ("left", "right", "body"):
                error = self.tracking_error(side)
                if error is None:
                    errors.append("--/--")
                else:
                    position_error, angle_error = error
                    angle_text = "--" if angle_error is None else f"{angle_error:.1f}deg"
                    errors.append(f"{position_error:.3f}m/{angle_text}")
                    self.tracking_samples[side] += 1
                    self.maxima[f"{side}_position_error"] = max(
                        self.maxima[f"{side}_position_error"], position_error)
                    if angle_error is not None:
                        self.maxima[f"{side}_rotation_error"] = max(
                            self.maxima[f"{side}_rotation_error"], angle_error)
            body_current = self.current["body"]
            body_target = self.target["body"]
            body_current_text = (
                "--"
                if body_current is None
                else f"({body_current[0]:+.3f},{body_current[1]:+.3f},{body_current[2]:+.3f})"
            )
            body_target_text = (
                "--"
                if body_target is None
                else f"({body_target[0]:+.3f},{body_target[1]:+.3f},{body_target[2]:+.3f})"
            )
            print(
                f"[21D] fsm={self.fsm} base=({dx:+.3f},{dy:+.3f},{dyaw:+.3f}) "
                f"torso_dq=({torso_dq[0]:+.3f},{torso_dq[1]:+.3f},"
                f"{torso_dq[2]:+.3f},{torso_dq[3]:+.3f}) "
                f"torso_q2={torso_q[1]:+.4f} torso_q3={torso_q[2]:+.4f} "
                f"arm_dq4/dq7(L/R)=({left_dq[3]:+.3f},{left_dq[6]:+.3f})/"
                f"({right_dq[3]:+.3f},{right_dq[6]:+.3f}) "
                f"joints(max|dq|): torso={torso:.3f} left={left:.3f} right={right:.3f} "
                f"cmd=({self.cmd[0]:+.3f},{self.cmd[1]:+.3f},{self.cmd[2]:+.3f}) "
                f"EE_error(L/R pos/rot)={errors[0]} | {errors[1]} "
                f"Body(cur/tgt)={body_current_text}/{body_target_text} "
                f"Body_error(pos/rot)={errors[2]}",
                flush=True,
            )
            self.last_print = now
        if self.duration > 0.0 and now - self.started >= self.duration:
            raise SystemExit

    def summary(self):
        print("[SUMMARY] maximum observed participation", flush=True)
        print(
            f"  base:  xy={self.maxima['base_xy']:.4f} m, yaw={self.maxima['base_yaw']:.4f} rad\n"
            f"  torso: max joint delta={self.maxima['torso']:.4f} rad; "
            f"per-joint max=({','.join(f'{v:.4f}' for v in self.maxima['torso_joints'])})\n"
            f"  torso_joint2 absolute range: "
            f"[{self.maxima['torso_joint2_min']:+.4f},"
            f"{self.maxima['torso_joint2_max']:+.4f}] rad\n"
            f"  torso_joint3 absolute range: "
            f"[{self.maxima['torso_joint3_min']:+.4f},"
            f"{self.maxima['torso_joint3_max']:+.4f}] rad\n"
            f"  left:  max joint delta={self.maxima['left']:.4f} rad\n"
            f"    per-joint max=({','.join(f'{v:.4f}' for v in self.maxima['left_joints'])})\n"
            f"    joint4/joint7={self.maxima['left_joints'][3]:.4f}/"
            f"{self.maxima['left_joints'][6]:.4f} rad\n"
            f"  right: max joint delta={self.maxima['right']:.4f} rad\n"
            f"    per-joint max=({','.join(f'{v:.4f}' for v in self.maxima['right_joints'])})\n"
            f"    joint4/joint7={self.maxima['right_joints'][3]:.4f}/"
            f"{self.maxima['right_joints'][6]:.4f} rad",
            flush=True,
        )
        print("  tracking maximums:", flush=True)
        for side in ("left", "right", "body"):
            samples = self.tracking_samples[side]
            if samples:
                print(
                    f"    {side}: position={self.maxima[f'{side}_position_error']:.4f} m, "
                    f"rotation={self.maxima[f'{side}_rotation_error']:.2f} deg "
                    f"({samples} paired samples)", flush=True)
            else:
                print(f"    {side}: unavailable (0 paired samples)", flush=True)
        checks = {
            "base": self.maxima["base_xy"] >= 0.01 or self.maxima["base_yaw"] >= 0.02,
            "torso": self.maxima["torso"] >= 0.01,
            "left arm": self.maxima["left"] >= 0.01,
            "right arm": self.maxima["right"] >= 0.01,
        }
        for name, passed in checks.items():
            print(f"[{'PASS' if passed else 'INFO'}] {name} participation {'observed' if passed else 'not yet above threshold'}")
        joint2_passed = self.maxima["torso_joint2_max"] <= 1e-3
        print(
            f"[{'PASS' if joint2_passed else 'FAIL'}] torso_joint2 "
            f"maximum={self.maxima['torso_joint2_max']:+.4f} rad "
            f"(required <= +0.0010 rad)",
            flush=True,
        )
        joint3_passed = self.maxima["torso_joint3_max"] <= 1e-3
        print(
            f"[{'PASS' if joint3_passed else 'FAIL'}] torso_joint3 "
            f"maximum={self.maxima['torso_joint3_max']:+.4f} rad "
            f"(required <= +0.0010 rad)",
            flush=True,
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=0.0, help="seconds; 0 runs until Ctrl+C")
    args = parser.parse_args()
    rclpy.init()
    node = WholeBodyMonitor(args.duration)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
