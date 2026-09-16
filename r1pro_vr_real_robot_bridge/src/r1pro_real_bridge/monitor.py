"""Low-rate status monitor for the real-robot bridge."""

import math
import time

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, String


class Monitor(Node):
    def __init__(self):
        super().__init__("r1pro_real_bridge_monitor")
        self.values = {}
        self.stamps = {}
        self.create_subscription(Odometry, "/r1pro/real/odom",
                                 lambda m: self.store("odom", m), 10)
        self.create_subscription(JointState, "/r1pro/real/joint_states",
                                 lambda m: self.store("joints", m), 10)
        self.create_subscription(TwistStamped, "/motion_target/target_speed_chassis",
                                 lambda m: self.store("base_cmd", m), 10)
        self.create_subscription(String, "/r1pro/real/gate_state",
                                 lambda m: self.store("gate", m), 10)
        self.create_subscription(Bool, "/r1pro/real/vr_targets_ready",
                                 lambda m: self.store("targets_ready", m), 10)
        self.create_subscription(Int32, "/fsm_state", lambda m: self.store("fsm", m), 10)
        for side in ("left", "right", "body"):
            self.create_subscription(PoseStamped, f"/{side}_current_pose",
                                     lambda m, n=side: self.store(f"{n}_current", m.pose), 10)
            self.create_subscription(Pose, f"/{side}_target",
                                     lambda m, n=side: self.store(f"{n}_target", m), 10)
        self.create_timer(0.5, self.report)

    def store(self, name, value):
        self.values[name] = value
        self.stamps[name] = time.monotonic()

    def age(self, name, now):
        return "--" if name not in self.stamps else f"{now-self.stamps[name]:.3f}s"

    def report(self):
        now = time.monotonic()
        odom = self.values.get("odom")
        cmd = self.values.get("base_cmd")
        gate = getattr(self.values.get("gate"), "data", "--")
        if gate.startswith(("HOLD:joint_step", "HOLD:reset_")):
            gate = f"\033[91m{gate}\033[0m"
        elif gate.startswith(("RESETTING:", "HOLD:vr_mode_",
                              "HOLD:vr_targets_", "HOLD:ocs_reinitializing")):
            gate = f"\033[93m{gate}\033[0m"
        fsm = getattr(self.values.get("fsm"), "data", "--")
        targets_ready = getattr(self.values.get("targets_ready"), "data", "--")
        pose = "--" if odom is None else (
            f"({odom.pose.pose.position.x:+.3f},{odom.pose.pose.position.y:+.3f})")
        velocity = "--" if cmd is None else (
            f"({cmd.twist.linear.x:+.3f},{cmd.twist.linear.y:+.3f},"
            f"{cmd.twist.angular.z:+.3f})")
        joints = self.values.get("joints")
        torso = "--" if joints is None or len(joints.position) < 4 else (
            "(" + ",".join(f"{q:+.3f}" for q in joints.position[:4]) + ")")
        errors = []
        for side in ("left", "right", "body"):
            current = self.values.get(f"{side}_current")
            target = self.values.get(f"{side}_target")
            if current is None or target is None:
                errors.append(f"{side}=--")
                continue
            dp = math.sqrt(sum((getattr(current.position, axis) -
                                getattr(target.position, axis)) ** 2
                               for axis in ("x", "y", "z")))
            dot = abs(sum(getattr(current.orientation, axis) *
                          getattr(target.orientation, axis)
                          for axis in ("x", "y", "z", "w")))
            angle = 2.0 * math.acos(max(-1.0, min(1.0, dot)))
            errors.append(f"{side}={dp:.3f}m/{math.degrees(angle):.1f}deg")
        print(f"[REAL21D] gate={gate} fsm={fsm} targets_ready={targets_ready} "
              f"odom={pose}/{self.age('odom', now)} "
              f"joints_age={self.age('joints', now)} base_cmd={velocity}/"
              f"{self.age('base_cmd', now)} torso={torso} EE({' '.join(errors)})", flush=True)


def main():
    rclpy.init()
    node = Monitor()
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
