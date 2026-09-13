#!/usr/bin/env python3
"""VR target bridge using the controller's immediate Pose streaming inputs."""

import importlib.util
import os
import sys

from geometry_msgs.msg import Pose


BASELINE = os.environ["R1PRO_WBC_BASELINE"]
SOURCE = os.path.join(BASELINE, "scripts", "isaac_target_ros_bridge.py")
spec = importlib.util.spec_from_file_location("frozen_isaac_target_bridge", SOURCE)
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)


class IsaacTargetRosStreamBridge(module.IsaacTargetRosBridge):
    def __init__(self):
        super().__init__()
        self.stream_publishers = {
            side: self.create_publisher(Pose, f"/{side}_target", 1)
            for side in self.sides
        }
        self.get_logger().info(
            "VR streaming mode enabled: /left_target, /right_target, /body_target "
            "use immediate Pose updates (no repeated MoveL replanning)"
        )

    @staticmethod
    def make_pose(pose):
        msg = Pose()
        msg.position.x, msg.position.y, msg.position.z = pose[:3]
        (
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        ) = pose[3:]
        return msg

    def publish_pair(self, reason):
        if not self.pair_ready():
            return False

        # Publish a complete snapshot every time. The three callbacks are
        # immediate reference updates; none creates/restarts a MoveL buffer.
        for side in self.sides:
            self.stream_publishers[side].publish(self.make_pose(self.target_pose[side]))

        self.pair_sequence += 1
        if not self.initial_pair_published:
            self.get_logger().warning(
                f"Opened synchronized three-target streaming gate: "
                f"triple={self.pair_sequence} reason={reason}"
            )
            for side in self.sides:
                pose = self.target_pose[side]
                self.get_logger().info(
                    f"Initial {side} target: position=[{pose[0]:.3f}, "
                    f"{pose[1]:.3f}, {pose[2]:.3f}], quaternion_xyzw="
                    f"[{pose[3]:.3f}, {pose[4]:.3f}, {pose[5]:.3f}, {pose[6]:.3f}]"
                )
            self.initial_pair_published = True
        return True


def main():
    module.rclpy.init()
    node = None
    try:
        node = IsaacTargetRosStreamBridge()
        module.rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if module.rclpy.ok():
            module.rclpy.shutdown()


if __name__ == "__main__":
    main()
