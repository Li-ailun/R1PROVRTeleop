"""Publish live three-pose OCS2 targets directly from the real VR stream."""

import importlib.util
import math
import os
from pathlib import Path

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.node import Node
from teleoperation_msg_ros2.msg import VrPose


REFERENCE = Path(os.environ["R1PRO_VR_ISAAC_BRIDGE"]) / "scripts/vr_pose_to_isaac_targets.py"
spec = importlib.util.spec_from_file_location("validated_vr_math", REFERENCE)
vr_math = importlib.util.module_from_spec(spec)
spec.loader.exec_module(vr_math)


def pose_tuple(msg):
    p, q = msg.pose.position, msg.pose.orientation
    return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)


class RealVrTargetBridge(Node):
    def __init__(self):
        super().__init__("r1pro_real_vr_target_bridge")
        self.declare_parameter("target_rate_hz", 20.0)
        self.current = {side: None for side in ("left", "right", "body")}
        self.target_anchor = dict(self.current)
        self.last_target = dict(self.current)
        self.vr_anchor = None
        self.latest_vr = None
        self.previous_mode = None
        self.target_publishers = {
            side: self.create_publisher(Pose, f"/{side}_target", 1)
            for side in self.current
        }
        for side in self.current:
            self.create_subscription(
                PoseStamped, f"/{side}_current_pose",
                lambda msg, name=side: self.current_cb(name, msg), 10)
        self.create_subscription(VrPose, "/vr_pose", self.vr_cb, 10)
        self.create_timer(1.0 / float(self.get_parameter("target_rate_hz").value),
                          self.publish_targets)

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

    def mapped_pose(self, side, current):
        p0, q0 = self.vr_anchor[side]
        p, q = current
        delta = vr_math.map_vector(tuple(float(p[i]) - float(p0[i]) for i in range(3)))
        anchor = self.target_anchor[side]
        position = tuple(anchor[i] + delta[i] for i in range(3))
        r_delta_vr = vr_math.mat_mul(vr_math.quat_matrix(q0),
                                     vr_math.transpose(vr_math.quat_matrix(q)))
        rotation = vr_math.mat_mul(
            vr_math.mat_mul(vr_math.C, r_delta_vr), vr_math.transpose(vr_math.C))
        rotation = vr_math.mat_mul(rotation, vr_math.quat_matrix(anchor[3:]))
        return position + vr_math.matrix_quat(rotation)

    def publish_targets(self):
        if self.latest_vr is None or not all(self.current.values()):
            return
        vr = vr_math.VrTargetBridge.vr_poses(self.latest_vr)
        if vr is None:
            return
        mode = self.latest_vr["control_mode"]
        previous = self.previous_mode
        self.previous_mode = mode
        if mode != 0:
            self.vr_anchor = None
            return
        if previous != 0 or self.vr_anchor is None:
            self.vr_anchor = vr
            self.target_anchor = dict(self.current)
            self.last_target = dict(self.current)
            self.get_logger().info("mode 0 anchored to current real-robot poses")
            return
        for side in self.current:
            if side == "left" and self.latest_vr["left_disconnect"]:
                continue
            if side == "right" and self.latest_vr["right_disconnect"]:
                continue
            value = self.mapped_pose(side, vr[side])
            self.last_target[side] = value
            msg = Pose()
            (msg.position.x, msg.position.y, msg.position.z,
             msg.orientation.x, msg.orientation.y,
             msg.orientation.z, msg.orientation.w) = value
            self.target_publishers[side].publish(msg)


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
