#!/usr/bin/env python3
"""
Read-only/debug R1 Pro VR mapper.

INPUT:
    /vr_pose  (teleoperation_msg_ros2/msg/VrPose)

OUTPUTS (debug-only):
    /r1pro_vr_mapper/state
    /r1pro_vr_mapper/debug/left_delta_pose
    /r1pro_vr_mapper/debug/right_delta_pose
    /r1pro_vr_mapper/debug/left_target_pose
    /r1pro_vr_mapper/debug/right_target_pose

SERVICES:
    /r1pro_vr_mapper/activate   (std_srvs/srv/Trigger)
    /r1pro_vr_mapper/hold       (std_srvs/srv/Trigger)

IMPORTANT:
    This node publishes NO robot command topics.

Safety:
    - startup is HOLD
    - invalid controller pose -> HOLD
    - stale /vr_pose -> HOLD
    - tracking recovery does NOT auto-reactivate
    - activate always reanchors both controllers

Phase-1 scope:
    - Quest raw pose calibration conversion
    - tracking validity
    - HOLD/ACTIVE/reanchor state machine
    - relative SE(3)
    - debug targets only

HMD activation-yaw alignment is enabled in this debug stage. At activation,
the HMD yaw defines a frozen control frame with +x=forward, +y=left, +z=up.
The frame is held constant throughout ACTIVE; later head motion does not remap
the controller targets.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String
from std_srvs.srv import Trigger
from teleoperation_msg_ros2.msg import VrPose


_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from vr_mapper_math import (  # noqa: E402
    MapperState,
    Pose,
    R1ProVRMapperCore,
    control_frame_rotation_from_hmd_pose,
    pose_is_valid,
    quaternion_is_valid,
    quest_raw_pose_to_ros_like,
)


def _msg_array(msg, name: str, expected_len: int):
    value = getattr(msg, name)
    a = np.asarray(value, dtype=np.float64).reshape(-1)
    if a.size != expected_len:
        raise ValueError(f"{name}: expected {expected_len} values, got {a.size}")
    return a


def _to_pose_stamped(node: Node, pose: Pose, frame_id: str) -> PoseStamped:
    out = PoseStamped()
    out.header.stamp = node.get_clock().now().to_msg()
    out.header.frame_id = frame_id

    out.pose.position.x = float(pose.position[0])
    out.pose.position.y = float(pose.position[1])
    out.pose.position.z = float(pose.position[2])

    out.pose.orientation.x = float(pose.quaternion_xyzw[0])
    out.pose.orientation.y = float(pose.quaternion_xyzw[1])
    out.pose.orientation.z = float(pose.quaternion_xyzw[2])
    out.pose.orientation.w = float(pose.quaternion_xyzw[3])

    return out


class R1ProVRMapperNode(Node):
    def __init__(self) -> None:
        super().__init__("r1pro_vr_mapper")

        self.declare_parameter("vr_pose_topic", "/vr_pose")
        self.declare_parameter("stale_timeout_s", 0.25)
        self.declare_parameter("zero_position_norm_threshold_m", 1e-4)
        self.declare_parameter("require_both_controllers", True)
        self.declare_parameter("tracking_loss_grace_s", 0.25)
        self.declare_parameter("publish_rate_hz", 60.0)

        self.vr_pose_topic = (
            self.get_parameter("vr_pose_topic").get_parameter_value().string_value
        )
        self.stale_timeout_s = (
            self.get_parameter("stale_timeout_s").get_parameter_value().double_value
        )
        self.zero_position_norm_threshold_m = (
            self.get_parameter("zero_position_norm_threshold_m")
            .get_parameter_value()
            .double_value
        )
        self.require_both_controllers = (
            self.get_parameter("require_both_controllers")
            .get_parameter_value()
            .bool_value
        )
        self.tracking_loss_grace_s = (
            self.get_parameter("tracking_loss_grace_s")
            .get_parameter_value()
            .double_value
        )
        self.publish_rate_hz = (
            self.get_parameter("publish_rate_hz").get_parameter_value().double_value
        )

        self.core = R1ProVRMapperCore()

        self.last_vr_receive_monotonic: Optional[float] = None
        self.latest_head_pose: Optional[Pose] = None
        self.latest_left_pose: Optional[Pose] = None
        self.latest_right_pose: Optional[Pose] = None
        self.latest_head_valid = False
        self.latest_left_valid = False
        self.latest_right_valid = False
        self.left_invalid_since_monotonic: Optional[float] = None
        self.right_invalid_since_monotonic: Optional[float] = None

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.sub = self.create_subscription(
            VrPose,
            self.vr_pose_topic,
            self._on_vr_pose,
            qos,
        )

        self.state_pub = self.create_publisher(
            String,
            "/r1pro_vr_mapper/state",
            10,
        )
        self.left_delta_pub = self.create_publisher(
            PoseStamped,
            "/r1pro_vr_mapper/debug/left_delta_pose",
            10,
        )
        self.right_delta_pub = self.create_publisher(
            PoseStamped,
            "/r1pro_vr_mapper/debug/right_delta_pose",
            10,
        )
        self.left_target_pub = self.create_publisher(
            PoseStamped,
            "/r1pro_vr_mapper/debug/left_target_pose",
            10,
        )
        self.right_target_pub = self.create_publisher(
            PoseStamped,
            "/r1pro_vr_mapper/debug/right_target_pose",
            10,
        )

        self.activate_srv = self.create_service(
            Trigger,
            "/r1pro_vr_mapper/activate",
            self._on_activate,
        )
        self.hold_srv = self.create_service(
            Trigger,
            "/r1pro_vr_mapper/hold",
            self._on_hold,
        )

        timer_period = 1.0 / max(self.publish_rate_hz, 1.0)
        self.timer = self.create_timer(timer_period, self._on_timer)

        self.get_logger().info("R1ProVRMapperNode started in DEBUG-ONLY mode.")
        self.get_logger().info("No robot command topics are published.")
        self.get_logger().info(f"Input: {self.vr_pose_topic}")
        self.get_logger().info("Initial state: HOLD")
        self.get_logger().info(
            f"Tracking-loss grace: {self.tracking_loss_grace_s:.3f} s"
        )
        self.get_logger().info(
            "HMD activation-yaw enabled: local +Y=forward, -X=left, +Z=up; "
            "control_frame freezes on ACTIVE."
        )

    def _set_hold(self, reason: str) -> None:
        was_active = self.core.state == MapperState.ACTIVE
        self.core.hold(reason)

        if was_active:
            self.get_logger().warning(f"ACTIVE -> HOLD: {reason}")

    def _on_vr_pose(self, msg: VrPose) -> None:
        self.last_vr_receive_monotonic = time.monotonic()

        try:
            head_p_raw = _msg_array(msg, "head_position", 3)
            head_q_raw = _msg_array(msg, "head_quaternion", 4)
            left_p_raw = _msg_array(msg, "left_position", 3)
            left_q_raw = _msg_array(msg, "left_quaternion", 4)
            right_p_raw = _msg_array(msg, "right_position", 3)
            right_q_raw = _msg_array(msg, "right_quaternion", 4)
        except Exception as exc:
            self.latest_head_valid = False
            self.latest_left_valid = False
            self.latest_right_valid = False
            self._set_hold(f"malformed_vr_pose: {exc}")
            return

        # HMD orientation is needed only when entering ACTIVE. HMD position is
        # not part of arm motion mapping, so do not apply controller zero-position
        # sentinel logic to the head pose. Once ACTIVE, HMD tracking may change
        # without rotating the already-frozen control frame.
        self.latest_head_valid = (
            np.all(np.isfinite(head_p_raw))
            and quaternion_is_valid(head_q_raw)
        )
        if self.latest_head_valid:
            self.latest_head_pose = quest_raw_pose_to_ros_like(head_p_raw, head_q_raw)
        else:
            self.latest_head_pose = None

        msg_left_valid = bool(getattr(msg, "left_valid", True))
        msg_right_valid = bool(getattr(msg, "right_valid", True))

        self.latest_left_valid = msg_left_valid and pose_is_valid(
            left_p_raw,
            left_q_raw,
            zero_position_norm_threshold_m=self.zero_position_norm_threshold_m,
        )
        self.latest_right_valid = msg_right_valid and pose_is_valid(
            right_p_raw,
            right_q_raw,
            zero_position_norm_threshold_m=self.zero_position_norm_threshold_m,
        )

        now_mono = self.last_vr_receive_monotonic

        if self.latest_left_valid:
            self.latest_left_pose = quest_raw_pose_to_ros_like(left_p_raw, left_q_raw)
            self.left_invalid_since_monotonic = None
        else:
            # Keep the last valid pose during a short grace interval so a single
            # Quest [0,0,0] sentinel frame freezes the target instead of instantly
            # dropping ACTIVE. Persistent invalid tracking still forces HOLD.
            if self.left_invalid_since_monotonic is None:
                self.left_invalid_since_monotonic = now_mono

        if self.latest_right_valid:
            self.latest_right_pose = quest_raw_pose_to_ros_like(right_p_raw, right_q_raw)
            self.right_invalid_since_monotonic = None
        else:
            if self.right_invalid_since_monotonic is None:
                self.right_invalid_since_monotonic = now_mono

        if self.core.state == MapperState.ACTIVE:
            left_invalid_too_long = (
                not self.latest_left_valid
                and self.left_invalid_since_monotonic is not None
                and now_mono - self.left_invalid_since_monotonic
                >= self.tracking_loss_grace_s
            )
            right_invalid_too_long = (
                not self.latest_right_valid
                and self.right_invalid_since_monotonic is not None
                and now_mono - self.right_invalid_since_monotonic
                >= self.tracking_loss_grace_s
            )

            if self.require_both_controllers:
                if left_invalid_too_long or right_invalid_too_long:
                    self._set_hold("controller_tracking_invalid_persistent")
                    return
            else:
                if left_invalid_too_long and right_invalid_too_long:
                    self._set_hold("all_controller_tracking_invalid_persistent")
                    return

    def _on_activate(self, request: Trigger.Request, response: Trigger.Response):
        del request

        if self.last_vr_receive_monotonic is None:
            response.success = False
            response.message = "No /vr_pose received yet."
            return response

        age = time.monotonic() - self.last_vr_receive_monotonic
        if age > self.stale_timeout_s:
            response.success = False
            response.message = (
                f"/vr_pose stale ({age:.3f}s > {self.stale_timeout_s:.3f}s)."
            )
            return response

        if (
            not self.latest_left_valid
            or not self.latest_right_valid
            or self.latest_left_pose is None
            or self.latest_right_pose is None
        ):
            response.success = False
            response.message = "Both controller poses must be valid before activation."
            return response

        if not self.latest_head_valid or self.latest_head_pose is None:
            response.success = False
            response.message = "HMD orientation must be valid before activation."
            return response

        try:
            R_WF = control_frame_rotation_from_hmd_pose(self.latest_head_pose)
        except Exception as exc:
            response.success = False
            response.message = f"Cannot construct HMD-yaw control frame: {exc}"
            return response

        # Debug mode: EE anchors are identity in the frozen control frame.
        self.core.activate(
            self.latest_left_pose,
            self.latest_right_pose,
            left_ee_anchor=Pose.identity(),
            right_ee_anchor=Pose.identity(),
            control_frame_R_world=R_WF,
        )

        yaw_deg = float(np.degrees(np.arctan2(R_WF[1, 0], R_WF[0, 0])))
        response.success = True
        response.message = (
            f"ACTIVE. Controllers reanchored; HMD-yaw control_frame frozen "
            f"(yaw={yaw_deg:.1f} deg). Debug EE anchors are identity; "
            "no robot commands are published."
        )
        self.get_logger().info(response.message)
        return response

    def _on_hold(self, request: Trigger.Request, response: Trigger.Response):
        del request
        self._set_hold("operator_hold")
        response.success = True
        response.message = "HOLD. Controller anchors cleared."
        return response

    def _on_timer(self) -> None:
        now_mono = time.monotonic()

        if self.last_vr_receive_monotonic is not None:
            age = now_mono - self.last_vr_receive_monotonic
            if self.core.state == MapperState.ACTIVE and age > self.stale_timeout_s:
                self._set_hold(
                    f"vr_pose_stale_{age:.3f}s_gt_{self.stale_timeout_s:.3f}s"
                )

        # Also enforce persistent controller invalidity from the timer. During the
        # grace interval the mapper keeps the last valid pose, i.e. target freeze.
        if self.core.state == MapperState.ACTIVE:
            left_invalid_too_long = (
                not self.latest_left_valid
                and self.left_invalid_since_monotonic is not None
                and now_mono - self.left_invalid_since_monotonic
                >= self.tracking_loss_grace_s
            )
            right_invalid_too_long = (
                not self.latest_right_valid
                and self.right_invalid_since_monotonic is not None
                and now_mono - self.right_invalid_since_monotonic
                >= self.tracking_loss_grace_s
            )
            if self.require_both_controllers:
                if left_invalid_too_long or right_invalid_too_long:
                    self._set_hold("controller_tracking_invalid_persistent")
            else:
                if left_invalid_too_long and right_invalid_too_long:
                    self._set_hold("all_controller_tracking_invalid_persistent")

        state_msg = String()
        state_msg.data = (
            f"state={self.core.state.value};"
            f"hold_reason={self.core.last_hold_reason};"
            f"head_valid={int(self.latest_head_valid)};"
            f"left_valid={int(self.latest_left_valid)};"
            f"right_valid={int(self.latest_right_valid)}"
        )
        self.state_pub.publish(state_msg)

        if self.core.state != MapperState.ACTIVE:
            return

        if self.latest_left_pose is None or self.latest_right_pose is None:
            return

        try:
            left_delta, right_delta, left_target, right_target = self.core.update(
                self.latest_left_pose,
                self.latest_right_pose,
            )
        except Exception as exc:
            self._set_hold(f"mapper_update_exception: {exc}")
            return

        self.left_delta_pub.publish(
            _to_pose_stamped(self, left_delta, "control_frame")
        )
        self.right_delta_pub.publish(
            _to_pose_stamped(self, right_delta, "control_frame")
        )

        self.left_target_pub.publish(
            _to_pose_stamped(self, left_target, "control_frame")
        )
        self.right_target_pub.publish(
            _to_pose_stamped(self, right_target, "control_frame")
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = R1ProVRMapperNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._set_hold("shutdown")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
