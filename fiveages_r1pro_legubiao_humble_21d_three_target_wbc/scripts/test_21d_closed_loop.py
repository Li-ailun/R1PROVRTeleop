#!/usr/bin/env python3
"""Drive isolated OCS2 through zero-target and 21D dual-target stages."""

import json
import math
import os
import socket
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32


TORSO = [f"torso_joint{i}" for i in range(1, 5)]
LEFT = [f"left_joint{i}" for i in range(1, 8)]
RIGHT = [f"right_joint{i}" for i in range(1, 8)]
ALL_JOINTS = TORSO + LEFT + RIGHT
FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ROS_UDP_PORT = int(os.environ.get("R1PRO_TARGET_ROS_UDP_PORT", "49353"))
RESET = [
    0.47, -1.12, -1.24, 0.0,
    0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0,
    0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0,
]


def yaw_from_quaternion(qx, qy, qz, qw):
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def quaternion_multiply(first, second):
    ax, ay, az, aw = first
    bx, by, bz, bw = second
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def pose_tuple(message):
    p, q = message.pose.position, message.pose.orientation
    return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def position_error(first, second):
    return math.sqrt(sum((first[index] - second[index]) ** 2 for index in range(3)))


class ClosedLoopTest(Node):
    def __init__(self):
        super().__init__("r1pro_21d_closed_loop_test")
        self.fsm = None
        self.joints = None
        self.base = None
        self.command = (0.0, 0.0, 0.0)
        self.current = {"left": None, "right": None}
        self.forwarded = {"left": None, "right": None}
        self.max_command = [0.0, 0.0, 0.0]
        self.fsm_publisher = self.create_publisher(Int32, "/fsm_command", 10)
        self.enable_publisher = self.create_publisher(Bool, "/r1pro/sphere_enable", 10)
        self.drop_odom_publisher = self.create_publisher(Bool, "/r1pro/test_drop_odom", 10)
        self.create_subscription(
            Int32, "/fsm_state", lambda msg: setattr(self, "fsm", msg.data), FSM_QOS
        )
        self.create_subscription(JointState, "/isaac/joint_states", self.joint_callback, 20)
        self.create_subscription(JointState, "/joint_states", self.joint_callback, 20)
        self.create_subscription(Odometry, "/r1pro/odom", self.odom_callback, 20)
        self.create_subscription(Twist, "/cmd_vel", self.command_callback, 20)
        self.subscriptions_keepalive = []
        for side in ("left", "right"):
            self.subscriptions_keepalive.append(
                self.create_subscription(
                    PoseStamped,
                    f"/{side}_current_pose",
                    lambda msg, arm=side: self.current.__setitem__(arm, pose_tuple(msg)),
                    10,
                )
            )
            self.subscriptions_keepalive.append(
                self.create_subscription(
                    PoseStamped,
                    f"/{side}_target/stamped",
                    lambda msg, arm=side: self.forwarded.__setitem__(arm, pose_tuple(msg)),
                    10,
                )
            )

    def joint_callback(self, message):
        values = dict(zip(message.name, message.position))
        if all(name in values and math.isfinite(values[name]) for name in ALL_JOINTS):
            self.joints = values

    def odom_callback(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError("non-finite odometry")
        self.base = (p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def command_callback(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError("non-finite base command")
        if math.hypot(values[0], values[1]) > 0.2005 or abs(values[2]) > 0.3005:
            raise RuntimeError(f"base command escaped watchdog limits: {values}")
        self.command = values
        for index, value in enumerate(values):
            self.max_command[index] = max(self.max_command[index], abs(value))

    def spin_until(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(description)
            rclpy.spin_once(self, timeout_sec=0.02)

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def publish_fsm(self, state):
        message = Int32()
        message.data = state
        # Controller activation and its first state publication can precede
        # DDS discovery of /fsm_command by a short interval. Keep publishing
        # until the commanded state is observed so the test cannot fail on a
        # one-shot discovery race.
        deadline = time.monotonic() + 15.0
        while self.fsm != state:
            if time.monotonic() >= deadline:
                raise TimeoutError(f"controller did not enter FSM state {state}")
            self.fsm_publisher.publish(message)
            rclpy.spin_once(self, timeout_sec=0.10)

    def publish_enable(self, enabled):
        message = Bool()
        message.data = enabled
        for _ in range(10):
            self.enable_publisher.publish(message)
            rclpy.spin_once(self, timeout_sec=0.02)

    def publish_drop_odom(self, drop):
        message = Bool()
        message.data = drop
        for _ in range(5):
            self.drop_odom_publisher.publish(message)
            rclpy.spin_once(self, timeout_sec=0.02)

    @staticmethod
    def send_target(side, pose):
        packet = json.dumps(
            {"kind": "target", "side": side, "pose": pose}, separators=(",", ":")
        ).encode("utf-8")
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            udp.sendto(packet, ("127.0.0.1", ROS_UDP_PORT))

    def send_dual_target(self, targets):
        self.forwarded = {"left": None, "right": None}
        for _ in range(5):
            for side in ("left", "right"):
                self.send_target(side, targets[side])
            self.spin_for(0.04)
        self.spin_until(
            lambda: all(self.forwarded.values()), 5.0, "sphere bridge did not forward both targets"
        )

    def capture(self):
        return dict(self.joints), tuple(self.base)

    def group_delta(self, initial, names):
        return max(abs(self.joints[name] - initial[name]) for name in names)


def translated(origins, dx=0.0, dy=0.0, dz=0.0):
    return {
        side: (
            pose[0] + dx,
            pose[1] + dy,
            pose[2] + dz,
            *pose[3:],
        )
        for side, pose in origins.items()
    }


def yaw_rotated(origins, angle):
    rotation = (0.0, 0.0, math.sin(0.5 * angle), math.cos(0.5 * angle))
    result = {}
    for side, pose in origins.items():
        x = math.cos(angle) * pose[0] - math.sin(angle) * pose[1]
        y = math.sin(angle) * pose[0] + math.cos(angle) * pose[1]
        result[side] = (x, y, pose[2], *quaternion_multiply(rotation, pose[3:]))
    return result


def main():
    rclpy.init()
    node = ClosedLoopTest()
    try:
        try:
            node.spin_until(
                lambda: node.fsm == 2
                and node.joints is not None
                and node.base is not None
                and all(node.current.values()),
                30.0,
                "required startup feedback timeout",
            )
        except TimeoutError:
            missing = []
            if node.fsm != 2:
                missing.append(f"HOLD(fsm={node.fsm})")
            if node.joints is None:
                missing.append("18 joint states")
            if node.base is None:
                missing.append("odometry")
            for side in ("left", "right"):
                if node.current[side] is None:
                    missing.append(f"{side} current pose")
            raise TimeoutError("missing startup feedback: " + ", ".join(missing))
        node.publish_enable(False)

        # Put mock hardware through the same reset posture used on the real
        # robot before measuring OCS2 takeover.  This makes the test exercise
        # the configured elbow reference rather than the xacro's legacy mock
        # hardware startup values.
        node.publish_fsm(1)
        node.spin_until(lambda: node.fsm == 1, 5.0, "HOME transition timeout")
        node.spin_until(
            lambda: max(
                abs(node.joints[name] - target)
                for name, target in zip(ALL_JOINTS, RESET)
            ) < 0.015,
            8.0,
            "mock hardware did not reach real-robot reset posture",
        )
        node.publish_fsm(2)
        node.spin_until(lambda: node.fsm == 2, 5.0, "HOLD transition timeout")
        print(
            "[START] base="
            f"({node.base[0]:+.4f},{node.base[1]:+.4f},{node.base[2]:+.4f}) joints="
            + " ".join(f"{name}={node.joints[name]:+.4f}" for name in ALL_JOINTS),
            flush=True,
        )
        node.publish_fsm(3)

        idle_joints, idle_base = node.capture()
        idle_max = {"joint": 0.0, "xy": 0.0, "yaw": 0.0, "linear": 0.0, "omega": 0.0}
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            idle_max["joint"] = max(
                idle_max["joint"],
                max(abs(node.joints[name] - idle_joints[name]) for name in ALL_JOINTS),
            )
            idle_max["xy"] = max(
                idle_max["xy"],
                math.hypot(node.base[0] - idle_base[0], node.base[1] - idle_base[1]),
            )
            idle_max["yaw"] = max(idle_max["yaw"], abs(node.base[2] - idle_base[2]))
            idle_max["linear"] = max(idle_max["linear"], math.hypot(*node.command[:2]))
            idle_max["omega"] = max(idle_max["omega"], abs(node.command[2]))
        print(
            "[IDLE] "
            f"joint={idle_max['joint']:.4f} rad base_xy={idle_max['xy']:.4f} m "
            f"base_yaw={idle_max['yaw']:.4f} rad cmd_linear={idle_max['linear']:.4f} m/s "
            f"cmd_yaw={idle_max['omega']:.4f} rad/s",
            flush=True,
        )
        print(
            "[IDLE-END] joints="
            + " ".join(f"{name}={node.joints[name]:+.4f}" for name in ALL_JOINTS),
            flush=True,
        )
        if idle_max["joint"] > 0.02:
            raise RuntimeError("zero-target upper-body drift exceeds 0.02 rad")
        if idle_max["xy"] > 0.005 or idle_max["yaw"] > 0.01:
            raise RuntimeError("zero-target base drift exceeds idle gate")
        if idle_max["linear"] > 0.01 or idle_max["omega"] > 0.02:
            raise RuntimeError("zero-target base command exceeds idle gate")
        print("[PASS] six-second zero-target gate", flush=True)

        origins = dict(node.current)
        node.publish_enable(True)

        # Common rigid transforms should be solved predominantly by the base,
        # because that preserves the nominal upper-body posture.
        base_stages = (
            ("forward", translated(origins, dx=0.06), 0),
            ("lateral", translated(origins, dy=0.06), 1),
            ("yaw", yaw_rotated(origins, math.radians(10.0)), 2),
        )
        base_motion = [0.0, 0.0, 0.0]
        for name, targets, component in base_stages:
            stage_base = tuple(node.base)
            stage_command = list(node.max_command)
            node.send_dual_target(targets)
            node.spin_for(8.0)
            if component < 2:
                base_motion[component] = abs(node.base[component] - stage_base[component])
            else:
                base_motion[component] = abs(node.base[2] - stage_base[2])
            command_peak = max(
                abs(node.max_command[component] - stage_command[component]),
                abs(node.command[component]),
            )
            print(
                f"[BASE-{name}] motion={base_motion[component]:.4f} "
                f"command_component={command_peak:.4f}",
                flush=True,
            )

        if base_motion[0] < 0.01 or base_motion[1] < 0.01 or base_motion[2] < 0.02:
            raise RuntimeError(f"base did not participate in all x/y/yaw stages: {base_motion}")
        print("[PASS] holonomic base x/y/yaw closed-loop participation", flush=True)

        # A non-rigid dual target cannot be satisfied by the planar base alone:
        # common lift recruits the torso while opposite lateral offsets require
        # independent left/right-arm motion.
        upper_start, _ = node.capture()
        upper_targets = {
            "left": translated({"left": origins["left"]}, dy=0.05, dz=0.08)["left"],
            "right": translated({"right": origins["right"]}, dy=-0.05, dz=0.08)["right"],
        }
        initial_errors = {
            side: position_error(node.current[side], upper_targets[side])
            for side in ("left", "right")
        }
        node.send_dual_target(upper_targets)
        maxima = {"torso": 0.0, "left": 0.0, "right": 0.0}
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            maxima["torso"] = max(maxima["torso"], node.group_delta(upper_start, TORSO))
            maxima["left"] = max(maxima["left"], node.group_delta(upper_start, LEFT))
            maxima["right"] = max(maxima["right"], node.group_delta(upper_start, RIGHT))
        final_errors = {
            side: position_error(node.current[side], upper_targets[side])
            for side in ("left", "right")
        }
        print(
            "[UPPER] "
            f"torso={maxima['torso']:.4f} left={maxima['left']:.4f} "
            f"right={maxima['right']:.4f} "
            f"error L={initial_errors['left']:.4f}->{final_errors['left']:.4f} "
            f"R={initial_errors['right']:.4f}->{final_errors['right']:.4f}",
            flush=True,
        )
        if maxima["torso"] < 0.005:
            raise RuntimeError("waist/torso participation not observed")
        if maxima["left"] < 0.01 or maxima["right"] < 0.01:
            raise RuntimeError("both-arm participation not observed")
        if any(final_errors[side] >= 0.8 * initial_errors[side] for side in ("left", "right")):
            raise RuntimeError("dual end-effector errors did not decrease sufficiently")
        print("[PASS] dual-arm plus waist closed-loop participation and error reduction", flush=True)

        node.publish_enable(False)
        node.publish_fsm(2)
        node.spin_for(1.0)
        if math.hypot(*node.command[:2]) > 1e-6 or abs(node.command[2]) > 1e-6:
            raise RuntimeError(f"non-zero base command after HOLD: {node.command}")
        print("[PASS] HOLD disarmed targets and forced zero base command", flush=True)

        # The controller itself (independent of the relay watchdog) must leave
        # OCS2 when base feedback becomes stale.
        node.publish_drop_odom(False)
        node.publish_fsm(3)
        node.publish_drop_odom(True)
        node.spin_until(lambda: node.fsm == 2, 5.0, "stale odometry did not force HOLD")
        node.spin_for(0.5)
        if math.hypot(*node.command[:2]) > 1e-6 or abs(node.command[2]) > 1e-6:
            raise RuntimeError(f"non-zero command after odometry-loss HOLD: {node.command}")
        node.publish_drop_odom(False)
        print("[PASS] stale odometry forced HOLD and zero base command", flush=True)
        print("[PASS] isolated 21D closed-loop test complete", flush=True)
    except Exception as error:
        print(f"[FAIL] {error}", flush=True)
        try:
            node.publish_drop_odom(False)
            node.publish_enable(False)
            node.publish_fsm(2)
        finally:
            raise SystemExit(1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
