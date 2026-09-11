#!/usr/bin/env python3
"""Phase-3 safety-gated command bridge: Quest VR mapper -> Galaxea RelaxedIK.

IMPORTANT:
- Starts DISARMED. It does NOT create robot target publishers until the explicit
  SetBool service is called with data=true and every arming check passes.
- V1 launcher enables LEFT arm only. Right arm stays command-disabled.
- No automatic re-arm after HOLD, tracking loss, stale data, or fault.
- Phase-3 assumes torso and chassis remain physically fixed.

Command outputs when armed:
- /motion_target/target_pose_arm_left
- /motion_target/target_pose_arm_right (only if command_right=true)

The Galaxea RelaxedIK pose_callback ignores PoseStamped.header.frame_id and
interprets numeric values in torso_link4. Therefore all command numerics are
expressed in torso_link4.
"""

from __future__ import annotations

import math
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
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from command_safety_math import (  # noqa: E402
    clamp_delta_pose,
    pose_distance,
    quaternion_angle_rad,
    slew_pose,
)
from robot_target_math import robot_target_from_control_delta  # noqa: E402
from vr_mapper_math import Pose, quaternion_to_rotation_matrix  # noqa: E402


LEFT_CMD_TOPIC = "/motion_target/target_pose_arm_left"
RIGHT_CMD_TOPIC = "/motion_target/target_pose_arm_right"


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


def _rotation_distance_deg(R0: np.ndarray, R1: np.ndarray) -> float:
    R = np.asarray(R1) @ np.asarray(R0).T
    c = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    return math.degrees(math.acos(c))


class R1ProRelaxedIKCommandBridge(Node):
    def __init__(self) -> None:
        super().__init__("r1pro_relaxedik_command_bridge")

        # Conservative Phase-3 defaults. V1 is left-arm only.
        params = {
            "command_left": True,
            "command_right": False,
            "publish_rate_hz": 30.0,
            "robot_pose_stale_timeout_s": 0.50,
            "mapper_state_stale_timeout_s": 0.35,
            "delta_stale_timeout_s": 0.30,
            "tf_lookup_timeout_s": 0.25,
            "arm_translation_tolerance_m": 0.005,
            "arm_rotation_tolerance_deg": 2.0,
            "command_deadband_translation_m": 0.003,
            "command_deadband_rotation_deg": 1.0,
            "max_translation_radius_m": 0.020,
            "trip_translation_radius_m": 0.050,
            "max_rotation_deg": 5.0,
            "trip_rotation_deg": 15.0,
            "max_linear_speed_mps": 0.020,
            "max_angular_speed_deg_s": 10.0,
            "tracking_error_trip_m": 0.030,
            "tracking_error_trip_deg": 12.0,
            "torso_translation_drift_trip_m": 0.010,
            "torso_rotation_drift_trip_deg": 1.0,
            "graph_check_period_s": 0.50,
            "tf_check_period_s": 0.20,
            "block_if_debug_bridge_present": True,
        }
        for name, value in params.items():
            self.declare_parameter(name, value)
        for name, default in params.items():
            value = self.get_parameter(name).value
            setattr(self, name, value)

        if not self.command_left and not self.command_right:
            raise RuntimeError("At least one of command_left/command_right must be true")
        if self.max_translation_radius_m <= 0.0:
            raise RuntimeError("max_translation_radius_m must be > 0")
        if self.trip_translation_radius_m < self.max_translation_radius_m:
            raise RuntimeError("trip_translation_radius_m must be >= max_translation_radius_m")
        if self.trip_rotation_deg < self.max_rotation_deg:
            raise RuntimeError("trip_rotation_deg must be >= max_rotation_deg")
        if self.publish_rate_hz <= 0.0:
            raise RuntimeError("publish_rate_hz must be > 0")

        input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        anchor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.mapper_active = False
        self.mapper_state_data = ""
        self.latest_mapper_state_mono: Optional[float] = None
        self.anchor_valid = False
        self.command_enabled = False
        self.fault_reason: Optional[str] = None

        self.latest_left_ee: Optional[Pose] = None
        self.latest_right_ee: Optional[Pose] = None
        self.latest_left_ee_mono: Optional[float] = None
        self.latest_right_ee_mono: Optional[float] = None
        self.latest_left_delta_F: Optional[Pose] = None
        self.latest_right_delta_F: Optional[Pose] = None
        self.latest_left_delta_mono: Optional[float] = None
        self.latest_right_delta_mono: Optional[float] = None

        self.left_anchor_T: Optional[Pose] = None
        self.right_anchor_T: Optional[Pose] = None
        self.R_B_T_activation: Optional[np.ndarray] = None
        self.p_B_T_activation: Optional[np.ndarray] = None
        self.left_command_T: Optional[Pose] = None
        self.right_command_T: Optional[Pose] = None

        self.left_command_pub = None
        self.right_command_pub = None
        self.last_graph_check_mono = 0.0
        self.last_tf_check_mono = 0.0

        self.create_subscription(String, "/r1pro_vr_mapper/state", self._on_mapper_state, input_qos)
        self.create_subscription(PoseStamped, "/r1pro_vr_mapper/debug/left_delta_pose", self._on_left_delta, input_qos)
        self.create_subscription(PoseStamped, "/r1pro_vr_mapper/debug/right_delta_pose", self._on_right_delta, input_qos)
        self.create_subscription(PoseStamped, "/relaxed_ik/motion_control/pose_ee_arm_left", self._on_left_ee, input_qos)
        self.create_subscription(PoseStamped, "/relaxed_ik/motion_control/pose_ee_arm_right", self._on_right_ee, input_qos)

        ns = "/r1pro_vr_command_bridge"
        self.state_pub = self.create_publisher(String, f"{ns}/state", 10)
        self.left_anchor_pub = self.create_publisher(PoseStamped, f"{ns}/debug/left_anchor_pose", anchor_qos)
        self.right_anchor_pub = self.create_publisher(PoseStamped, f"{ns}/debug/right_anchor_pose", anchor_qos)
        self.left_raw_target_pub = self.create_publisher(PoseStamped, f"{ns}/debug/left_raw_target_pose", 10)
        self.right_raw_target_pub = self.create_publisher(PoseStamped, f"{ns}/debug/right_raw_target_pose", 10)
        self.left_limited_target_pub = self.create_publisher(PoseStamped, f"{ns}/debug/left_limited_target_pose", 10)
        self.right_limited_target_pub = self.create_publisher(PoseStamped, f"{ns}/debug/right_limited_target_pose", 10)
        self.left_command_debug_pub = self.create_publisher(PoseStamped, f"{ns}/debug/left_command_pose", 10)
        self.right_command_debug_pub = self.create_publisher(PoseStamped, f"{ns}/debug/right_command_pose", 10)

        self.create_service(SetBool, f"{ns}/set_command_enable", self._on_set_command_enable)
        self.create_service(Trigger, f"{ns}/reset_fault", self._on_reset_fault)

        self.command_timer = self.create_timer(1.0 / float(self.publish_rate_hz), self._on_command_timer)
        self.state_timer = self.create_timer(0.50, self._publish_state)

        self.get_logger().warn("PHASE-3 COMMAND BRIDGE STARTED DISARMED.")
        self.get_logger().warn("No robot target publishers exist until set_command_enable(data=true) passes all checks.")
        self.get_logger().info(
            f"Arm selection: left={bool(self.command_left)}, right={bool(self.command_right)}; "
            f"workspace radius={self.max_translation_radius_m:.3f} m; "
            f"orientation={self.max_rotation_deg:.1f} deg."
        )
        self.get_logger().info(
            "No automatic re-arm after HOLD/fault. Phase-3 assumes torso and chassis are fixed."
        )
        self._publish_state()

    def _publish_state(self) -> None:
        if self.fault_reason is not None:
            state = "FAULT"
        elif self.command_enabled:
            state = "ARMED"
        elif self.mapper_active and self.anchor_valid:
            state = "READY"
        else:
            state = "DISARMED"
        msg = String()
        msg.data = (
            f"state={state};mapper_active={int(self.mapper_active)};"
            f"anchor_valid={int(self.anchor_valid)};command_enabled={int(self.command_enabled)};"
            f"left={int(bool(self.command_left))};right={int(bool(self.command_right))};"
            f"fault={self.fault_reason or 'none'}"
        )
        self.state_pub.publish(msg)

    def _on_left_ee(self, msg: PoseStamped) -> None:
        self.latest_left_ee = _pose_from_msg(msg)
        self.latest_left_ee_mono = time.monotonic()

    def _on_right_ee(self, msg: PoseStamped) -> None:
        self.latest_right_ee = _pose_from_msg(msg)
        self.latest_right_ee_mono = time.monotonic()

    def _on_left_delta(self, msg: PoseStamped) -> None:
        self.latest_left_delta_F = _pose_from_msg(msg)
        self.latest_left_delta_mono = time.monotonic()
        self._publish_raw_target("left")

    def _on_right_delta(self, msg: PoseStamped) -> None:
        self.latest_right_delta_F = _pose_from_msg(msg)
        self.latest_right_delta_mono = time.monotonic()
        self._publish_raw_target("right")

    def _publish_raw_target(self, side: str) -> None:
        if not self.mapper_active or not self.anchor_valid or self.R_B_T_activation is None:
            return
        if side == "left":
            anchor, delta, pub = self.left_anchor_T, self.latest_left_delta_F, self.left_raw_target_pub
        else:
            anchor, delta, pub = self.right_anchor_T, self.latest_right_delta_F, self.right_raw_target_pub
        if anchor is None or delta is None:
            return
        try:
            target = robot_target_from_control_delta(anchor, delta, self.R_B_T_activation)
            pub.publish(_to_pose_stamped(self, target, "torso_link4"))
        except Exception as exc:
            self.get_logger().error(f"{side} raw target math failed: {exc}")

    def _fresh(self, stamp: Optional[float], timeout_s: float) -> bool:
        return stamp is not None and (time.monotonic() - stamp) <= timeout_s

    def _capture_activation_anchor(self) -> bool:
        required = []
        if self.command_left:
            required.append(("left_ee", self.latest_left_ee, self.latest_left_ee_mono))
        if self.command_right:
            required.append(("right_ee", self.latest_right_ee, self.latest_right_ee_mono))
        for name, pose, mono in required:
            if pose is None or not self._fresh(mono, float(self.robot_pose_stale_timeout_s)):
                self.get_logger().error(f"Cannot capture activation anchor: {name} missing/stale")
                return False

        try:
            tf_msg = self.tf_buffer.lookup_transform(
                "base_link", "torso_link4", Time(),
                timeout=Duration(seconds=float(self.tf_lookup_timeout_s)),
            )
        except TransformException as exc:
            self.get_logger().error(f"Cannot capture base_link->torso_link4 TF: {exc}")
            return False

        q = np.array([
            tf_msg.transform.rotation.x, tf_msg.transform.rotation.y,
            tf_msg.transform.rotation.z, tf_msg.transform.rotation.w,
        ], dtype=np.float64)
        self.R_B_T_activation = quaternion_to_rotation_matrix(q)
        self.p_B_T_activation = np.array([
            tf_msg.transform.translation.x,
            tf_msg.transform.translation.y,
            tf_msg.transform.translation.z,
        ], dtype=np.float64)

        if self.command_left:
            self.left_anchor_T = self.latest_left_ee.copy()
            self.left_command_T = self.left_anchor_T.copy()
            self.left_anchor_pub.publish(_to_pose_stamped(self, self.left_anchor_T, "torso_link4"))
        if self.command_right:
            self.right_anchor_T = self.latest_right_ee.copy()
            self.right_command_T = self.right_anchor_T.copy()
            self.right_anchor_pub.publish(_to_pose_stamped(self, self.right_anchor_T, "torso_link4"))

        self.anchor_valid = True
        pitch_deg = float(np.degrees(np.arctan2(
            -self.R_B_T_activation[2, 0],
            np.sqrt(self.R_B_T_activation[0, 0] ** 2 + self.R_B_T_activation[1, 0] ** 2),
        )))
        self.get_logger().info(
            f"READY: activation anchors captured in torso_link4; base->torso pitch={pitch_deg:.2f} deg."
        )
        self._publish_state()
        return True

    def _on_mapper_state(self, msg: String) -> None:
        self.mapper_state_data = msg.data
        self.latest_mapper_state_mono = time.monotonic()
        active = _is_active_state(msg.data)
        if active and not self.mapper_active:
            self.mapper_active = True
            self.anchor_valid = False
            if self.fault_reason is None:
                self._capture_activation_anchor()
        elif not active and self.mapper_active:
            self.mapper_active = False
            self._disarm("mapper_not_active", clear_anchor=True)
        self._publish_state()

    def _full_node_names(self) -> list[str]:
        out = []
        for name, ns in self.get_node_names_and_namespaces():
            ns = ns.rstrip("/")
            out.append(f"{ns}/{name}" if ns else f"/{name}")
        return out

    def _graph_safety_reason(self) -> Optional[str]:
        names = self._full_node_names()
        if names.count("/r1pro_relaxedik_command_bridge") > 1:
            return "duplicate_command_bridge_node"
        if "/vr_controller" in names:
            return "vr_controller_present"
        if bool(self.block_if_debug_bridge_present) and "/r1pro_relaxedik_bridge_debug" in names:
            return "phase2_debug_bridge_present"

        for topic, enabled in ((LEFT_CMD_TOPIC, self.command_left), (RIGHT_CMD_TOPIC, self.command_right)):
            if not enabled:
                continue
            infos = self.get_publishers_info_by_topic(topic)
            external = [i for i in infos if i.node_name != self.get_name()]
            if external:
                who = ",".join(sorted({f"{i.node_namespace}/{i.node_name}" for i in external}))
                return f"external_publisher_on_{topic}:{who}"
        return None

    def _data_safety_reason(self, require_near_zero: bool) -> Optional[str]:
        if not self.mapper_active or not self.anchor_valid:
            return "mapper_not_ready"
        if not self._fresh(self.latest_mapper_state_mono, float(self.mapper_state_stale_timeout_s)):
            return "mapper_state_stale"

        sides = []
        if self.command_left:
            sides.append(("left", self.latest_left_delta_F, self.latest_left_delta_mono, self.latest_left_ee_mono))
        if self.command_right:
            sides.append(("right", self.latest_right_delta_F, self.latest_right_delta_mono, self.latest_right_ee_mono))

        for side, delta, delta_mono, ee_mono in sides:
            if delta is None or not self._fresh(delta_mono, float(self.delta_stale_timeout_s)):
                return f"{side}_delta_missing_or_stale"
            if not self._fresh(ee_mono, float(self.robot_pose_stale_timeout_s)):
                return f"{side}_ee_missing_or_stale"
            trans = float(np.linalg.norm(delta.position))
            rot_deg = math.degrees(quaternion_angle_rad(delta.quaternion_xyzw))
            if require_near_zero:
                if trans > float(self.arm_translation_tolerance_m):
                    return f"{side}_delta_not_zero_translation_{trans:.4f}m"
                if rot_deg > float(self.arm_rotation_tolerance_deg):
                    return f"{side}_delta_not_zero_rotation_{rot_deg:.2f}deg"
            else:
                if trans > float(self.trip_translation_radius_m):
                    return f"{side}_translation_trip_{trans:.4f}m"
                if rot_deg > float(self.trip_rotation_deg):
                    return f"{side}_rotation_trip_{rot_deg:.2f}deg"
        return None

    def _tf_drift_reason(self) -> Optional[str]:
        if not self.anchor_valid or self.R_B_T_activation is None or self.p_B_T_activation is None:
            return "activation_tf_missing"
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                "base_link", "torso_link4", Time(),
                timeout=Duration(seconds=float(self.tf_lookup_timeout_s)),
            )
        except TransformException as exc:
            return f"base_to_torso_tf_unavailable:{exc}"
        q = np.array([
            tf_msg.transform.rotation.x, tf_msg.transform.rotation.y,
            tf_msg.transform.rotation.z, tf_msg.transform.rotation.w,
        ], dtype=np.float64)
        R = quaternion_to_rotation_matrix(q)
        p = np.array([
            tf_msg.transform.translation.x,
            tf_msg.transform.translation.y,
            tf_msg.transform.translation.z,
        ], dtype=np.float64)
        trans_drift = float(np.linalg.norm(p - self.p_B_T_activation))
        rot_drift = _rotation_distance_deg(self.R_B_T_activation, R)
        if trans_drift > float(self.torso_translation_drift_trip_m):
            return f"torso_translation_drift_{trans_drift:.4f}m"
        if rot_drift > float(self.torso_rotation_drift_trip_deg):
            return f"torso_rotation_drift_{rot_drift:.2f}deg"
        return None

    def _create_command_publishers(self) -> None:
        if self.command_left and self.left_command_pub is None:
            self.left_command_pub = self.create_publisher(PoseStamped, LEFT_CMD_TOPIC, 10)
        if self.command_right and self.right_command_pub is None:
            self.right_command_pub = self.create_publisher(PoseStamped, RIGHT_CMD_TOPIC, 10)

    def _destroy_command_publishers(self) -> None:
        if self.left_command_pub is not None:
            self.destroy_publisher(self.left_command_pub)
            self.left_command_pub = None
        if self.right_command_pub is not None:
            self.destroy_publisher(self.right_command_pub)
            self.right_command_pub = None

    def _disarm(self, reason: str, *, clear_anchor: bool = False) -> None:
        was_armed = self.command_enabled
        self.command_enabled = False
        self._destroy_command_publishers()
        if clear_anchor:
            self.anchor_valid = False
            self.left_anchor_T = None
            self.right_anchor_T = None
            self.left_command_T = None
            self.right_command_T = None
            self.R_B_T_activation = None
            self.p_B_T_activation = None
        if was_armed:
            self.get_logger().warn(f"COMMAND DISARMED: {reason}")
        self._publish_state()

    def _fault(self, reason: str) -> None:
        if self.fault_reason is None:
            self.fault_reason = reason
            self.get_logger().error(f"LATCHED FAULT: {reason}. Commands stopped; HOLD + reset_fault required.")
        self._disarm(reason, clear_anchor=True)
        self._publish_state()

    def _on_reset_fault(self, request, response):
        del request
        if self.mapper_active:
            response.success = False
            response.message = "Refuse reset while mapper ACTIVE. Call mapper /hold first."
            return response
        old = self.fault_reason
        self.fault_reason = None
        response.success = True
        response.message = f"Fault reset ({old or 'none'}). Re-ACTIVATE mapper before arming."
        self._publish_state()
        return response

    def _on_set_command_enable(self, request: SetBool.Request, response: SetBool.Response):
        if not request.data:
            self._disarm("operator_disable", clear_anchor=False)
            response.success = True
            response.message = "Command disabled. No robot target publishers remain."
            return response

        if self.command_enabled:
            response.success = True
            response.message = "Already armed."
            return response
        if self.fault_reason is not None:
            response.success = False
            response.message = f"Refuse arm: latched fault={self.fault_reason}"
            return response

        reason = self._graph_safety_reason()
        if reason is None:
            reason = self._data_safety_reason(require_near_zero=True)
        if reason is None:
            reason = self._tf_drift_reason()
        if reason is not None:
            response.success = False
            response.message = f"Refuse arm: {reason}"
            self.get_logger().warn(response.message)
            return response

        self.left_command_T = self.left_anchor_T.copy() if self.command_left else None
        self.right_command_T = self.right_anchor_T.copy() if self.command_right else None
        self._create_command_publishers()
        self.command_enabled = True

        # First command is exactly the activation-time current EE anchor.
        if self.command_left and self.left_command_pub is not None:
            msg = _to_pose_stamped(self, self.left_command_T, "torso_link4")
            self.left_command_pub.publish(msg)
            self.left_command_debug_pub.publish(msg)
        if self.command_right and self.right_command_pub is not None:
            msg = _to_pose_stamped(self, self.right_command_T, "torso_link4")
            self.right_command_pub.publish(msg)
            self.right_command_debug_pub.publish(msg)

        self.get_logger().warn("COMMAND ARMED. Initial command == captured current EE anchor.")
        response.success = True
        response.message = (
            "ARMED. Initial target=current anchor; workspace/rate/watchdog limits active. "
            "No automatic re-arm after HOLD/fault."
        )
        self._publish_state()
        return response

    def _apply_command_deadband(self, delta: Pose) -> Pose:
        p = np.asarray(delta.position, dtype=np.float64).reshape(3).copy()
        q = np.asarray(delta.quaternion_xyzw, dtype=np.float64).reshape(4).copy()
        if float(np.linalg.norm(p)) <= float(self.command_deadband_translation_m):
            p[:] = 0.0
        if math.degrees(quaternion_angle_rad(q)) <= float(self.command_deadband_rotation_deg):
            q = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
        return Pose(position=p, quaternion_xyzw=q)

    def _tracking_error_reason(self) -> Optional[str]:
        if self.command_left and self.latest_left_ee is not None and self.left_command_T is not None:
            dpos, drot = pose_distance(self.latest_left_ee, self.left_command_T)
            if dpos > float(self.tracking_error_trip_m):
                return f"left_tracking_error_{dpos:.4f}m"
            if math.degrees(drot) > float(self.tracking_error_trip_deg):
                return f"left_tracking_rotation_error_{math.degrees(drot):.2f}deg"
        if self.command_right and self.latest_right_ee is not None and self.right_command_T is not None:
            dpos, drot = pose_distance(self.latest_right_ee, self.right_command_T)
            if dpos > float(self.tracking_error_trip_m):
                return f"right_tracking_error_{dpos:.4f}m"
            if math.degrees(drot) > float(self.tracking_error_trip_deg):
                return f"right_tracking_rotation_error_{math.degrees(drot):.2f}deg"
        return None

    def _desired_limited_target(self, side: str) -> Optional[Pose]:
        if self.R_B_T_activation is None:
            return None
        if side == "left":
            anchor, delta, pub = self.left_anchor_T, self.latest_left_delta_F, self.left_limited_target_pub
        else:
            anchor, delta, pub = self.right_anchor_T, self.latest_right_delta_F, self.right_limited_target_pub
        if anchor is None or delta is None:
            return None

        delta = self._apply_command_deadband(delta)
        limited_delta = clamp_delta_pose(
            delta,
            max_translation_m=float(self.max_translation_radius_m),
            max_rotation_rad=math.radians(float(self.max_rotation_deg)),
        )
        target = robot_target_from_control_delta(anchor, limited_delta, self.R_B_T_activation)
        pub.publish(_to_pose_stamped(self, target, "torso_link4"))
        return target

    def _on_command_timer(self) -> None:
        if not self.command_enabled:
            return

        now = time.monotonic()
        reason = self._data_safety_reason(require_near_zero=False)
        if reason is not None:
            self._fault(reason)
            return

        reason = self._tracking_error_reason()
        if reason is not None:
            self._fault(reason)
            return

        if now - self.last_graph_check_mono >= float(self.graph_check_period_s):
            self.last_graph_check_mono = now
            reason = self._graph_safety_reason()
            if reason is not None:
                self._fault(reason)
                return

        if now - self.last_tf_check_mono >= float(self.tf_check_period_s):
            self.last_tf_check_mono = now
            reason = self._tf_drift_reason()
            if reason is not None:
                self._fault(reason)
                return

        dt = 1.0 / float(self.publish_rate_hz)
        max_dp = float(self.max_linear_speed_mps) * dt
        max_dr = math.radians(float(self.max_angular_speed_deg_s)) * dt

        if self.command_left:
            desired = self._desired_limited_target("left")
            if desired is None or self.left_command_T is None or self.left_command_pub is None:
                self._fault("left_command_state_invalid")
                return
            self.left_command_T = slew_pose(
                self.left_command_T, desired,
                max_translation_step_m=max_dp,
                max_rotation_step_rad=max_dr,
            )
            # Defense-in-depth: commanded target must remain inside the anchor envelope.
            dpos, drot = pose_distance(self.left_anchor_T, self.left_command_T)
            if dpos > float(self.max_translation_radius_m) + 1e-6:
                self._fault(f"left_internal_translation_limit_{dpos:.4f}m")
                return
            if math.degrees(drot) > float(self.max_rotation_deg) + 1e-3:
                self._fault(f"left_internal_rotation_limit_{math.degrees(drot):.2f}deg")
                return
            msg = _to_pose_stamped(self, self.left_command_T, "torso_link4")
            self.left_command_pub.publish(msg)
            self.left_command_debug_pub.publish(msg)

        if self.command_right:
            desired = self._desired_limited_target("right")
            if desired is None or self.right_command_T is None or self.right_command_pub is None:
                self._fault("right_command_state_invalid")
                return
            self.right_command_T = slew_pose(
                self.right_command_T, desired,
                max_translation_step_m=max_dp,
                max_rotation_step_rad=max_dr,
            )
            dpos, drot = pose_distance(self.right_anchor_T, self.right_command_T)
            if dpos > float(self.max_translation_radius_m) + 1e-6:
                self._fault(f"right_internal_translation_limit_{dpos:.4f}m")
                return
            if math.degrees(drot) > float(self.max_rotation_deg) + 1e-3:
                self._fault(f"right_internal_rotation_limit_{math.degrees(drot):.2f}deg")
                return
            msg = _to_pose_stamped(self, self.right_command_T, "torso_link4")
            self.right_command_pub.publish(msg)
            self.right_command_debug_pub.publish(msg)

    def shutdown_safely(self) -> None:
        self._disarm("shutdown", clear_anchor=True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = R1ProRelaxedIKCommandBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_safely()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
