#!/usr/bin/env python3
"""Monitor fixed-base torso/arm participation and dual EE tracking errors."""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState


class SphereMonitor(Node):
    def __init__(self):
        super().__init__("r1pro_18d_sphere_monitor")
        self.joints = None
        self.reference = None
        self.current = {"left": None, "right": None}
        self.target = {"left": None, "right": None}
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        for side in ("left", "right"):
            self.create_subscription(
                PoseStamped, f"/{side}_current_pose",
                lambda msg, arm=side: self.current.__setitem__(arm, msg), 10
            )
            self.create_subscription(
                PoseStamped, f"/{side}_target/stamped",
                lambda msg, arm=side: self.target.__setitem__(arm, msg), 10
            )
        self.create_timer(1.0, self.report)

    def on_joints(self, msg):
        values = dict(zip(msg.name, msg.position))
        self.joints = values
        if self.reference is None:
            self.reference = values.copy()

    @staticmethod
    def pose_error(current, target):
        if current is None or target is None:
            return None
        cp, tp = current.pose.position, target.pose.position
        position = math.sqrt((cp.x-tp.x)**2 + (cp.y-tp.y)**2 + (cp.z-tp.z)**2)
        cq, tq = current.pose.orientation, target.pose.orientation
        dot = abs(cq.x*tq.x + cq.y*tq.y + cq.z*tq.z + cq.w*tq.w)
        orientation = 2.0 * math.acos(max(-1.0, min(1.0, dot)))
        return position, orientation

    def group_delta(self, prefix, count):
        result = []
        for index in range(1, count + 1):
            name = f"{prefix}{index}"
            if name in self.joints and name in self.reference:
                result.append(self.joints[name] - self.reference[name])
        return result

    @staticmethod
    def format_values(values):
        return "[" + ", ".join(f"{value:+.3f}" for value in values) + "]"

    def report(self):
        if self.joints is None or self.reference is None:
            print("[WAIT] /joint_states", flush=True)
            return
        torso = self.group_delta("torso_joint", 4)
        left = self.group_delta("left_joint", 7)
        right = self.group_delta("right_joint", 7)
        print("\n[18D participation; joint delta from monitor start]", flush=True)
        print(f"torso {self.format_values(torso)}", flush=True)
        print(f"left  {self.format_values(left)}", flush=True)
        print(f"right {self.format_values(right)}", flush=True)
        for side in ("left", "right"):
            error = self.pose_error(self.current[side], self.target[side])
            if error is None:
                print(f"{side:5s} EE error: waiting for current pose/target", flush=True)
            else:
                print(
                    f"{side:5s} EE error: position={error[0]:.4f} m, "
                    f"orientation={math.degrees(error[1]):.2f} deg", flush=True
                )


def main():
    rclpy.init()
    node = SphereMonitor()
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
