"""Publish live three-pose OCS2 targets directly from the real VR stream."""

import importlib.util
import math
import os
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from teleoperation_msg_ros2.msg import VrPose

from .core import TargetReadyDelay


REFERENCE = Path(os.environ["R1PRO_VR_ISAAC_BRIDGE"]) / "scripts/vr_pose_to_isaac_targets.py"
spec = importlib.util.spec_from_file_location("validated_vr_math", REFERENCE)
vr_math = importlib.util.module_from_spec(spec)
spec.loader.exec_module(vr_math)
READY_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Validated real-robot convention in the controller anchor-local frame:
# invert X/Y tilt and pitch while keeping longitudinal Z wrist twist.
CONTROLLER_ROTATION_SIGNS = [
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
    [0.0, 0.0, 1.0],
]


def pose_tuple(msg):
    p, q = msg.pose.position, msg.pose.orientation
    return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def body_gate_diagnostic_text(gate, enabled=True):
    """Describe the exact decision made by the horizontal gate."""
    if not enabled:
        return "state=BYPASS direction=BYPASS"
    state = gate.state
    if state == gate.FORWARD_BACK:
        direction = "FORWARD" if gate.last_forward >= 0.0 else "BACKWARD"
        emitted = (gate.last_forward, 0.0)
    elif state == gate.LEFT_RIGHT:
        direction = "LEFT" if gate.last_left >= 0.0 else "RIGHT"
        emitted = (0.0, gate.last_left)
    else:
        direction = "STATIONARY"
        emitted = (0.0, 0.0)
    return (
        f"state={state} direction={direction} "
        f"step=({gate.last_forward:+.4f},{gate.last_left:+.4f}) "
        f"window=({gate.window_forward:+.4f},{gate.window_left:+.4f}) "
        f"emitted=({emitted[0]:+.4f},{emitted[1]:+.4f})"
    )


class RealBodyHorizontalGate:
    """Apply the validated single-axis gate after the existing real mapping."""

    def __init__(
        self,
        enabled,
        window_sec,
        activation_threshold_m,
        enter_ratio,
        hold_ratio,
        release_threshold_m,
        lateral_enter_ratio=None,
    ):
        self.enabled = bool(enabled)
        self.gate = vr_math.BodyHorizontalGate(
            window_sec=window_sec,
            activation_threshold_m=activation_threshold_m,
            enter_ratio=enter_ratio,
            lateral_enter_ratio=lateral_enter_ratio,
            hold_ratio=hold_ratio,
            release_threshold_m=release_threshold_m,
        )
        self.previous = None

    def reset(self, current):
        self.previous = tuple(current) if current is not None else None
        self.gate.reset()

    def position(self, anchor, vr_anchor, current, stamp):
        mapped_delta = vr_math.map_vector(tuple(
            float(current[index]) - float(vr_anchor[index])
            for index in range(3)
        ))
        if self.enabled:
            previous = self.previous if self.previous is not None else current
            mapped_step = vr_math.map_vector(tuple(
                float(current[index]) - float(previous[index])
                for index in range(3)
            ))
            self.previous = tuple(current)
            self.gate.update(mapped_step[0], mapped_step[1], stamp)
        return vr_math.body_target_position(
            anchor=anchor,
            mapped_delta=mapped_delta,
            scale=1.0,
            gate_output=(self.gate.output_x, self.gate.output_y),
            gate_enabled=self.enabled,
        )


class RealVrTargetBridge(Node):
    def __init__(self):
        super().__init__("r1pro_real_vr_target_bridge")
        self.declare_parameter("target_rate_hz", 20.0)
        self.declare_parameter("target_ready_delay_sec", 0.5)
        self.declare_parameter("body_horizontal_gate_enabled", True)
        self.declare_parameter("body_gate_window_sec", 0.30)
        self.declare_parameter("body_gate_activation_m", 0.005)
        self.declare_parameter("body_gate_enter_ratio", 1.8)
        self.declare_parameter("body_gate_lateral_enter_ratio", 0.8)
        self.declare_parameter("body_gate_hold_ratio", 0.8)
        self.declare_parameter("body_gate_release_m", 0.002)
        self.current = {side: None for side in ("left", "right", "body")}
        self.target_anchor = dict(self.current)
        self.last_target = dict(self.current)
        self.vr_anchor = None
        self.latest_vr = None
        self.previous_mode = None
        self.ready_delay = TargetReadyDelay(
            float(self.get_parameter("target_ready_delay_sec").value))
        self.targets_ready = False
        self.operator_paused = False
        self.body_horizontal_gate = RealBodyHorizontalGate(
            enabled=bool(self.get_parameter(
                "body_horizontal_gate_enabled").value),
            window_sec=float(self.get_parameter("body_gate_window_sec").value),
            activation_threshold_m=float(self.get_parameter(
                "body_gate_activation_m").value),
            enter_ratio=float(self.get_parameter("body_gate_enter_ratio").value),
            lateral_enter_ratio=float(self.get_parameter(
                "body_gate_lateral_enter_ratio").value),
            hold_ratio=float(self.get_parameter("body_gate_hold_ratio").value),
            release_threshold_m=float(self.get_parameter(
                "body_gate_release_m").value),
        )
        self.target_publishers = {
            side: self.create_publisher(Pose, f"/{side}_target", 1)
            for side in self.current
        }
        self.ready_pub = self.create_publisher(
            Bool, "/r1pro/real/vr_targets_ready", READY_QOS)
        self.body_gate_diagnostic_pub = self.create_publisher(
            String, "/r1pro/real/body_gate_state", 10)
        for side in self.current:
            self.create_subscription(
                PoseStamped, f"/{side}_current_pose",
                lambda msg, name=side: self.current_cb(name, msg), 10)
        self.create_subscription(VrPose, "/vr_pose", self.vr_cb, 10)
        self.create_subscription(
            Bool, "/r1pro/real/operator_pause", self.operator_pause_cb,
            READY_QOS)
        self.create_timer(1.0 / float(self.get_parameter("target_rate_hz").value),
                          self.publish_targets)
        self.publish_ready(False)
        self.get_logger().info(
            "Real BodyTarget horizontal single-axis gate "
            f"enabled={self.body_horizontal_gate.enabled}")

    def current_cb(self, side, msg):
        value = pose_tuple(msg)
        if side == "body" and math.sqrt(sum(v * v for v in value[:3])) < 0.2:
            return
        self.current[side] = value
        if self.target_anchor[side] is None:
            self.target_anchor[side] = value
            self.last_target[side] = value

    def vr_cb(self, msg):
        self.latest_vr = {
            "poses": {
                "left": [tuple(msg.left_position), tuple(msg.left_quaternion)],
                "right": [tuple(msg.right_position), tuple(msg.right_quaternion)],
                "body": [tuple(msg.head_position), tuple(msg.head_quaternion)],
            },
            "control_mode": int(msg.control_mode),
            "left_disconnect": bool(msg.left_disconnect_pressed),
            "right_disconnect": bool(msg.right_disconnect_pressed),
        }

    def operator_pause_cb(self, msg):
        paused = bool(msg.data)
        if paused == self.operator_paused:
            return
        self.operator_paused = paused
        self.vr_anchor = None
        self.body_horizontal_gate.reset(None)
        self.ready_delay.reset()
        self.publish_ready(False)
        if paused:
            self.get_logger().warning(
                "Operator pause active: three-target publication frozen")
        else:
            self.get_logger().info(
                "Operator resume requested: next mode-0 cycle will re-anchor all "
                "three targets and repeat target settling")

    def mapped_pose(self, side, current):
        p0, q0 = self.vr_anchor[side]
        p, q = current
        delta = vr_math.map_vector(tuple(float(p[i]) - float(p0[i]) for i in range(3)))
        anchor = self.target_anchor[side]
        if side == "body" and hasattr(self, "body_horizontal_gate"):
            position = self.body_horizontal_gate.position(
                anchor=anchor[:3],
                vr_anchor=p0,
                current=p,
                stamp=time.monotonic(),
            )
            diagnostic = String()
            diagnostic.data = body_gate_diagnostic_text(
                self.body_horizontal_gate.gate,
                enabled=self.body_horizontal_gate.enabled,
            )
            self.body_gate_diagnostic_pub.publish(diagnostic)
        else:
            position = tuple(anchor[i] + delta[i] for i in range(3))
        r_anchor_vr = vr_math.quat_matrix(q0)
        r_current_vr = vr_math.quat_matrix(q)
        if side == "body":
            # The HMD drives torso_link4 with the same orientation delta that
            # is already validated in Isaac.  Keep this independent from the
            # real-controller correction used by the two hand targets.
            r_delta_vr = vr_math.mat_mul(
                r_anchor_vr, vr_math.transpose(r_current_vr))
        else:
            r_local_vr = vr_math.mat_mul(
                vr_math.transpose(r_anchor_vr), r_current_vr)
            r_local_vr = vr_math.mat_mul(
                vr_math.mat_mul(CONTROLLER_ROTATION_SIGNS, r_local_vr),
                CONTROLLER_ROTATION_SIGNS,
            )
            r_delta_vr = vr_math.mat_mul(
                vr_math.mat_mul(r_anchor_vr, r_local_vr),
                vr_math.transpose(r_anchor_vr),
            )
        rotation = vr_math.mat_mul(
            vr_math.mat_mul(vr_math.C, r_delta_vr), vr_math.transpose(vr_math.C))
        rotation = vr_math.mat_mul(rotation, vr_math.quat_matrix(anchor[3:]))
        return position + vr_math.matrix_quat(rotation)

    def publish_ready(self, ready):
        ready = bool(ready)
        if ready == self.targets_ready and ready:
            return
        self.targets_ready = ready
        msg = Bool()
        msg.data = ready
        self.ready_pub.publish(msg)

    def publish_pose(self, side, value):
        self.last_target[side] = value
        msg = Pose()
        (msg.position.x, msg.position.y, msg.position.z,
         msg.orientation.x, msg.orientation.y,
         msg.orientation.z, msg.orientation.w) = value
        self.target_publishers[side].publish(msg)

    def publish_current_targets(self):
        for side, value in self.current.items():
            self.publish_pose(side, value)

    def publish_targets(self):
        if self.latest_vr is None or not all(self.current.values()):
            return
        if self.operator_paused:
            self.publish_ready(False)
            return
        vr = vr_math.VrTargetBridge.vr_poses(self.latest_vr)
        if vr is None:
            return
        mode = self.latest_vr["control_mode"]
        self.previous_mode = mode
        entered_mode0, ready = self.ready_delay.update(mode, time.monotonic())
        if mode != 0:
            self.vr_anchor = None
            self.body_horizontal_gate.reset(None)
            self.publish_ready(False)
            return
        if entered_mode0 or self.vr_anchor is None:
            self.vr_anchor = vr
            self.target_anchor = dict(self.current)
            self.last_target = dict(self.current)
            self.body_horizontal_gate.reset(vr["body"][0])
            self.publish_current_targets()
            self.publish_ready(False)
            self.get_logger().info(
                "mode 0 anchored to current real-robot poses; OCS2 output remains "
                "blocked during target settling")
            return
        if not ready:
            # Ignore controller motion during the mode transition and keep all
            # three targets coincident with the latest measured robot poses.
            self.vr_anchor = vr
            self.target_anchor = dict(self.current)
            self.body_horizontal_gate.reset(vr["body"][0])
            self.publish_current_targets()
            self.publish_ready(False)
            return
        if not self.targets_ready:
            self.vr_anchor = vr
            self.target_anchor = dict(self.current)
            self.body_horizontal_gate.reset(vr["body"][0])
            self.publish_current_targets()
            self.publish_ready(True)
            self.get_logger().info(
                "VR targets ready after anchor settling; mode 0 command gate may open")
            return
        for side in self.current:
            value = self.mapped_pose(side, vr[side])
            self.publish_pose(side, value)


def main():
    rclpy.init()
    node = RealVrTargetBridge()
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
