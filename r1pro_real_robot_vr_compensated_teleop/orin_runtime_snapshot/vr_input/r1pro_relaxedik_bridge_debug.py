#!/usr/bin/env python3
"""DEBUG-ONLY bridge from frozen VR deltas to RelaxedIK-frame robot targets.

This node DOES NOT publish any robot command topic.

Inputs:
- /r1pro_vr_mapper/state
- /r1pro_vr_mapper/debug/left_delta_pose
- /r1pro_vr_mapper/debug/right_delta_pose
- /relaxed_ik/motion_control/pose_ee_arm_left
- /relaxed_ik/motion_control/pose_ee_arm_right
- TF: base_link -> torso_link4

Outputs (debug only):
- /r1pro_vr_mapper/debug/left_robot_anchor_pose
- /r1pro_vr_mapper/debug/right_robot_anchor_pose
- /r1pro_vr_mapper/debug/left_robot_target_pose
- /r1pro_vr_mapper/debug/right_robot_target_pose
- /r1pro_vr_mapper/debug/relaxedik_bridge_state

Semantics locked from the running Galaxea RelaxedIK implementation:
- IK base: torso_link4
- IK EE: left_gripper_link / right_gripper_link
- target PoseStamped.header.frame_id is ignored by pose_callback; only numeric
  pose values are passed to solve_position(). Therefore target numeric values
  must be expressed in the RelaxedIK base frame, torso_link4.

Phase-2 assumption:
- torso and chassis are held fixed while validating dual-arm VR control.
- VR frozen control axes (+x forward,+y left,+z up) are interpreted as robot
  base_link semantic axes. The activation-time base_link->torso_link4 rotation
  is captured and used to express deltas in torso_link4.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from robot_target_math import robot_target_from_control_delta  # noqa: E402
from vr_mapper_math import Pose, quaternion_to_rotation_matrix  # noqa: E402


def _pose_from_msg(msg: PoseStamped) -> Pose:
    return Pose(
        position=np.array(
            [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z],
            dtype=np.float64,
        ),
        quaternion_xyzw=np.array(
            [
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ],
            dtype=np.float64,
        ),
    )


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


def _is_active_state(data: str) -> bool:
    return data.startswith("state=ACTIVE;") or data == "state=ACTIVE"


class R1ProRelaxedIKBridgeDebug(Node):
    def __init__(self) -> None:
        super().__init__("r1pro_relaxedik_bridge_debug")

        self.declare_parameter("robot_pose_stale_timeout_s", 0.50)
        self.declare_parameter("tf_lookup_timeout_s", 0.25)
        self.robot_pose_stale_timeout_s = (
            self.get_parameter("robot_pose_stale_timeout_s")
            .get_parameter_value()
            .double_value
        )
        self.tf_lookup_timeout_s = (
            self.get_parameter("tf_lookup_timeout_s").get_parameter_value().double_value
        )

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.latest_left_ee: Optional[Pose] = None
        self.latest_right_ee: Optional[Pose] = None
        self.latest_left_ee_mono: Optional[float] = None
        self.latest_right_ee_mono: Optional[float] = None

        self.left_anchor_T: Optional[Pose] = None
        self.right_anchor_T: Optional[Pose] = None
        self.R_B_T_activation: Optional[np.ndarray] = None
        self.mapper_active = False
        self.anchor_valid = False

        self.create_subscription(
            String,
            "/r1pro_vr_mapper/state",
            self._on_mapper_state,
            qos,
        )
        self.create_subscription(
            PoseStamped,
            "/r1pro_vr_mapper/debug/left_delta_pose",
            self._on_left_delta,
            qos,
        )
        self.create_subscription(
            PoseStamped,
            "/r1pro_vr_mapper/debug/right_delta_pose",
            self._on_right_delta,
            qos,
        )
        self.create_subscription(
            PoseStamped,
            "/relaxed_ik/motion_control/pose_ee_arm_left",
            self._on_left_ee,
            qos,
        )
        self.create_subscription(
            PoseStamped,
            "/relaxed_ik/motion_control/pose_ee_arm_right",
            self._on_right_ee,
            qos,
        )

        self.left_anchor_pub = self.create_publisher(
            PoseStamped,
            "/r1pro_vr_mapper/debug/left_robot_anchor_pose",
            10,
        )
        self.right_anchor_pub = self.create_publisher(
            PoseStamped,
            "/r1pro_vr_mapper/debug/right_robot_anchor_pose",
            10,
        )
        self.left_target_pub = self.create_publisher(
            PoseStamped,
            "/r1pro_vr_mapper/debug/left_robot_target_pose",
            10,
        )
        self.right_target_pub = self.create_publisher(
            PoseStamped,
            "/r1pro_vr_mapper/debug/right_robot_target_pose",
            10,
        )
        self.bridge_state_pub = self.create_publisher(
            String,
            "/r1pro_vr_mapper/debug/relaxedik_bridge_state",
            10,
        )

        self.get_logger().info("R1ProRelaxedIKBridgeDebug started in DEBUG-ONLY mode.")
        self.get_logger().info("NO /motion_target/* or /motion_control/* command topics are published.")
        self.get_logger().info(
            "RelaxedIK numeric target frame: torso_link4; EE: left/right_gripper_link."
        )
        self.get_logger().info(
            "At mapper ACTIVE: capture current RelaxedIK EE anchors and base_link->torso_link4 rotation."
        )

    def _publish_bridge_state(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.bridge_state_pub.publish(msg)

    def _on_left_ee(self, msg: PoseStamped) -> None:
        self.latest_left_ee = _pose_from_msg(msg)
        self.latest_left_ee_mono = time.monotonic()

    def _on_right_ee(self, msg: PoseStamped) -> None:
        self.latest_right_ee = _pose_from_msg(msg)
        self.latest_right_ee_mono = time.monotonic()

    def _clear_anchor(self, reason: str) -> None:
        self.left_anchor_T = None
        self.right_anchor_T = None
        self.R_B_T_activation = None
        self.anchor_valid = False
        self._publish_bridge_state(f"state=HOLD;reason={reason}")

    def _current_ee_is_fresh(self) -> tuple[bool, str]:
        now = time.monotonic()
        if self.latest_left_ee is None or self.latest_left_ee_mono is None:
            return False, "no_left_relaxedik_ee"
        if self.latest_right_ee is None or self.latest_right_ee_mono is None:
            return False, "no_right_relaxedik_ee"
        left_age = now - self.latest_left_ee_mono
        right_age = now - self.latest_right_ee_mono
        if left_age > self.robot_pose_stale_timeout_s:
            return False, f"left_relaxedik_ee_stale_{left_age:.3f}s"
        if right_age > self.robot_pose_stale_timeout_s:
            return False, f"right_relaxedik_ee_stale_{right_age:.3f}s"
        return True, ""

    def _capture_activation_anchor(self) -> bool:
        fresh, reason = self._current_ee_is_fresh()
        if not fresh:
            self._clear_anchor(reason)
            self.get_logger().error(
                f"Cannot capture robot EE anchors on ACTIVE: {reason}. Re-activate after EE feedback is fresh."
            )
            return False

        try:
            tf_msg = self.tf_buffer.lookup_transform(
                "base_link",
                "torso_link4",
                Time(),
                timeout=Duration(seconds=self.tf_lookup_timeout_s),
            )
        except TransformException as exc:
            self._clear_anchor(f"base_to_torso_tf_unavailable: {exc}")
            self.get_logger().error(
                "Cannot capture base_link->torso_link4 rotation on ACTIVE. "
                f"Re-activate after TF is available: {exc}"
            )
            return False

        q_B_T = np.array(
            [
                tf_msg.transform.rotation.x,
                tf_msg.transform.rotation.y,
                tf_msg.transform.rotation.z,
                tf_msg.transform.rotation.w,
            ],
            dtype=np.float64,
        )
        self.R_B_T_activation = quaternion_to_rotation_matrix(q_B_T)
        self.left_anchor_T = self.latest_left_ee.copy()
        self.right_anchor_T = self.latest_right_ee.copy()
        self.anchor_valid = True

        self.left_anchor_pub.publish(
            _to_pose_stamped(self, self.left_anchor_T, "torso_link4")
        )
        self.right_anchor_pub.publish(
            _to_pose_stamped(self, self.right_anchor_T, "torso_link4")
        )

        pitch_deg = float(
            np.degrees(
                np.arctan2(
                    -self.R_B_T_activation[2, 0],
                    np.sqrt(
                        self.R_B_T_activation[0, 0] ** 2
                        + self.R_B_T_activation[1, 0] ** 2
                    ),
                )
            )
        )
        self._publish_bridge_state(
            "state=ACTIVE_ANCHORED;frame=torso_link4;"
            f"base_to_torso_pitch_deg={pitch_deg:.2f}"
        )
        self.get_logger().info(
            "Robot EE anchors captured in torso_link4; "
            f"activation base_link->torso pitch={pitch_deg:.2f} deg."
        )
        return True

    def _on_mapper_state(self, msg: String) -> None:
        active = _is_active_state(msg.data)
        if active and not self.mapper_active:
            self.mapper_active = True
            self._capture_activation_anchor()
        elif not active and self.mapper_active:
            self.mapper_active = False
            self._clear_anchor("mapper_not_active")

    def _on_left_delta(self, msg: PoseStamped) -> None:
        if not self.mapper_active or not self.anchor_valid:
            return
        if self.left_anchor_T is None or self.R_B_T_activation is None:
            return
        delta_F = _pose_from_msg(msg)
        try:
            target_T = robot_target_from_control_delta(
                self.left_anchor_T,
                delta_F,
                self.R_B_T_activation,
            )
        except Exception as exc:
            self.anchor_valid = False
            self.get_logger().error(f"Left robot target math failed: {exc}")
            self._publish_bridge_state(f"state=ERROR;reason=left_target_math:{exc}")
            return
        self.left_target_pub.publish(
            _to_pose_stamped(self, target_T, "torso_link4")
        )

    def _on_right_delta(self, msg: PoseStamped) -> None:
        if not self.mapper_active or not self.anchor_valid:
            return
        if self.right_anchor_T is None or self.R_B_T_activation is None:
            return
        delta_F = _pose_from_msg(msg)
        try:
            target_T = robot_target_from_control_delta(
                self.right_anchor_T,
                delta_F,
                self.R_B_T_activation,
            )
        except Exception as exc:
            self.anchor_valid = False
            self.get_logger().error(f"Right robot target math failed: {exc}")
            self._publish_bridge_state(f"state=ERROR;reason=right_target_math:{exc}")
            return
        self.right_target_pub.publish(
            _to_pose_stamped(self, target_T, "torso_link4")
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = R1ProRelaxedIKBridgeDebug()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._clear_anchor("shutdown")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
