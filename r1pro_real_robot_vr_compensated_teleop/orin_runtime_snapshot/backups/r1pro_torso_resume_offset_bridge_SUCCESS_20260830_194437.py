#!/usr/bin/env python3

import copy
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from sensor_msgs.msg import JointState
from teleoperation_msg_ros2.msg import VrPose


def vec4(msg):
    if len(msg.position) < 4:
        return None
    return [float(msg.position[i]) for i in range(4)]


def fmt(v):
    if v is None:
        return "None"
    return "[" + ", ".join(f"{x:+.6f}" for x in v) + "]"


class TorsoResumeOffsetBridge(Node):

    def __init__(self):
        super().__init__("r1pro_torso_resume_offset_bridge")

        # /vr_pose and feedback are normally realtime/best-effort style.
        qos_sensor = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        # Official torso target currently offers:
        # RELIABLE + TRANSIENT_LOCAL.
        # BEST_EFFORT/VOLATILE subscriber is compatible and avoids
        # making our bridge stricter than downstream jointTracker.
        qos_official_target = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        # Downstream jointTracker requests BEST_EFFORT + VOLATILE.
        qos_output = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(
            VrPose,
            "/vr_pose",
            self.on_vr_pose,
            qos_sensor,
        )

        self.create_subscription(
            JointState,
            "/hdas/feedback_torso",
            self.on_feedback,
            qos_sensor,
        )

        self.create_subscription(
            JointState,
            "/motion_target/target_joint_state_torso_official",
            self.on_official_target,
            qos_official_target,
        )

        self.pub = self.create_publisher(
            JointState,
            "/motion_target/target_joint_state_torso",
            qos_output,
        )

        self.mode = None
        self.prev_mode = None

        self.latest_feedback = None

        # Absolute correction applied to official torso target.
        self.offset = [0.0, 0.0, 0.0, 0.0]

        # True after we have observed an official mode2 HOLD.
        self.hold_seen = False

        # True while total-reset signal is asserted.
        self.total_reset_active = False

        self.last_hold_log = False

        self.get_logger().info(
            "Torso resume-offset bridge started."
        )
        self.get_logger().info(
            "official: /motion_target/target_joint_state_torso_official"
        )
        self.get_logger().info(
            "output  : /motion_target/target_joint_state_torso"
        )

    def on_feedback(self, msg):
        q = vec4(msg)
        if q is not None:
            self.latest_feedback = q

    def on_vr_pose(self, msg):
        new_mode = int(msg.control_mode)
        reset = bool(msg.need_reset_to_init)

        self.prev_mode = self.mode
        self.mode = new_mode

        # ---------------------------------------------------------
        # TOTAL RESET:
        # Do not interfere with official initialization.
        # ---------------------------------------------------------
        if reset:
            if not self.total_reset_active:
                self.get_logger().warn(
                    "need_reset_to_init=true -> TOTAL RESET BYPASS; "
                    "offset cleared."
                )

            self.total_reset_active = True
            self.offset = [0.0, 0.0, 0.0, 0.0]
            self.hold_seen = False
            return

        if self.total_reset_active and not reset:
            self.get_logger().info(
                "Total reset signal released."
            )
            self.total_reset_active = False

        # ---------------------------------------------------------
        # OFFICIAL HOLD:
        # Preserve mode2. We do NOT fake mode0.
        # ---------------------------------------------------------
        if new_mode == 2:
            self.hold_seen = True

            if self.prev_mode != 2:
                self.get_logger().info(
                    "0 -> 2 HOLD detected. "
                    f"feedback={fmt(self.latest_feedback)}"
                )

        # Just informative. Actual re-anchor happens on the next
        # official torso target, which avoids cross-topic ordering races.
        if (
            self.prev_mode == 2
            and new_mode == 0
            and not self.total_reset_active
        ):
            self.get_logger().info(
                "2 -> 0 RESUME detected. "
                "Waiting for first official torso target..."
            )

    def on_official_target(self, msg):
        q_off = vec4(msg)

        if q_off is None:
            self.get_logger().warn(
                "Official torso JointState has fewer than 4 positions."
            )
            return

        # ---------------------------------------------------------
        # TOTAL RESET:
        # Exact pass-through. No correction.
        # ---------------------------------------------------------
        if self.total_reset_active:
            out = copy.deepcopy(msg)
            self.pub.publish(out)
            return

        # ---------------------------------------------------------
        # Real official HOLD:
        # During mode2 do not generate any additional torso command.
        #
        # Normally official vr_controller already stops publishing
        # here. This guard also blocks any scheduling-tail message.
        # ---------------------------------------------------------
        if self.mode == 2:
            return

        # ---------------------------------------------------------
        # First official torso target after HOLD -> ACTIVE:
        #
        # q_out = q_off + (q_feedback - q_off_first)
        #
        # Therefore the first corrected target exactly equals the
        # current physical torso position.
        # ---------------------------------------------------------
        if self.hold_seen:
            if self.latest_feedback is None:
                self.get_logger().warn(
                    "Resume target received but torso feedback is unavailable; "
                    "holding output."
                )
                return

            self.offset = [
                self.latest_feedback[i] - q_off[i]
                for i in range(4)
            ]

            corrected0 = [
                q_off[i] + self.offset[i]
                for i in range(4)
            ]

            self.get_logger().info(
                "\n"
                "========== TORSO RE-ANCHOR ==========\n"
                f"feedback     = {fmt(self.latest_feedback)}\n"
                f"official_0   = {fmt(q_off)}\n"
                f"new offset   = {fmt(self.offset)}\n"
                f"corrected_0  = {fmt(corrected0)}\n"
                "====================================="
            )

            self.hold_seen = False

        # ---------------------------------------------------------
        # Normal corrected output.
        # ---------------------------------------------------------
        out = copy.deepcopy(msg)

        p = list(out.position)

        for i in range(4):
            p[i] = q_off[i] + self.offset[i]

        out.position = p

        self.pub.publish(out)


def main():
    rclpy.init()

    node = TorsoResumeOffsetBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
