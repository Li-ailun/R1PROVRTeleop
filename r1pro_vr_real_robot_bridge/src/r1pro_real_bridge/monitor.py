"""Low-rate status monitor for the real-robot bridge."""

import math
import time

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, String


def wrap_degrees(angle):
    """Wrap an angle in degrees to the shortest signed representation."""
    return (float(angle) + 180.0) % 360.0 - 180.0


def quaternion_rpy_degrees(quaternion):
    """Return roll, pitch and yaw in degrees from an xyzw quaternion."""
    x, y, z, w = (float(value) for value in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1.0e-12:
        raise ValueError("quaternion norm is zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    roll = math.atan2(2.0 * (w * x + y * z),
                      1.0 - 2.0 * (x * x + y * y))
    pitch_sine = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(pitch_sine)
    yaw = math.atan2(2.0 * (w * z + x * y),
                     1.0 - 2.0 * (y * y + z * z))
    return tuple(math.degrees(value) for value in (roll, pitch, yaw))


def body_orientation_diagnostics(base_quaternion, target_quaternion,
                                 link4_quaternion):
    """Separate world-frame body tracking from base/link4 compensation."""
    base_rpy = quaternion_rpy_degrees(base_quaternion)
    target_rpy = quaternion_rpy_degrees(target_quaternion)
    link4_rpy = quaternion_rpy_degrees(link4_quaternion)
    return {
        "base_roll_deg": base_rpy[0],
        "base_pitch_deg": base_rpy[1],
        "base_yaw_deg": base_rpy[2],
        "target_roll_deg": target_rpy[0],
        "target_pitch_deg": target_rpy[1],
        "target_yaw_deg": target_rpy[2],
        "link4_roll_deg": link4_rpy[0],
        "link4_pitch_deg": link4_rpy[1],
        "link4_yaw_deg": link4_rpy[2],
        "link4_relative_base_yaw_deg": wrap_degrees(link4_rpy[2] - base_rpy[2]),
        "target_link4_yaw_error_deg": wrap_degrees(target_rpy[2] - link4_rpy[2]),
    }


def quaternion_tuple(orientation):
    return (orientation.x, orientation.y, orientation.z, orientation.w)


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
        self.create_subscription(Twist, "/cmd_vel",
                                 lambda m: self.store("base_raw", m), 10)
        self.create_subscription(String, "/r1pro/real/base_motion_state",
                                 lambda m: self.store("base_motion", m), 10)
        self.create_subscription(String, "/r1pro/real/gate_state",
                                 lambda m: self.store("gate", m), 10)
        self.create_subscription(Bool, "/r1pro/real/vr_targets_ready",
                                 lambda m: self.store("targets_ready", m), 10)
        self.create_subscription(String, "/r1pro/real/gripper_state",
                                 lambda m: self.store("grippers", m), 10)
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
        raw = self.values.get("base_raw")
        gate = getattr(self.values.get("gate"), "data", "--")
        if gate.startswith(("HOLD:joint_step", "HOLD:reset_")):
            gate = f"\033[91m{gate}\033[0m"
        elif gate.startswith(("RESETTING:", "HOLD:vr_mode_",
                              "HOLD:vr_targets_",
                              "HOLD:ocs_reinitializing")):
            gate = f"\033[93m{gate}\033[0m"
        fsm = getattr(self.values.get("fsm"), "data", "--")
        targets_ready = getattr(self.values.get("targets_ready"), "data", "--")
        grippers = getattr(self.values.get("grippers"), "data", "--")
        pose = "--" if odom is None else (
            f"({odom.pose.pose.position.x:+.3f},{odom.pose.pose.position.y:+.3f})")
        velocity = "--" if cmd is None else (
            f"({cmd.twist.linear.x:+.3f},{cmd.twist.linear.y:+.3f},"
            f"{cmd.twist.angular.z:+.3f})")
        raw_velocity = "--" if raw is None else (
            f"({raw.linear.x:+.3f},{raw.linear.y:+.3f},{raw.angular.z:+.3f})")
        base_motion = getattr(self.values.get("base_motion"), "data", "--")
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
        body_orientation = "BODY_RPY=--"
        body_current = self.values.get("body_current")
        body_target = self.values.get("body_target")
        if odom is not None and body_current is not None and body_target is not None:
            diagnostics = body_orientation_diagnostics(
                quaternion_tuple(odom.pose.pose.orientation),
                quaternion_tuple(body_target.orientation),
                quaternion_tuple(body_current.orientation),
            )
            body_orientation = (
                "BODY_RPY "
                f"target=({diagnostics['target_roll_deg']:+.1f},"
                f"{diagnostics['target_pitch_deg']:+.1f},"
                f"{diagnostics['target_yaw_deg']:+.1f})deg "
                f"link4=({diagnostics['link4_roll_deg']:+.1f},"
                f"{diagnostics['link4_pitch_deg']:+.1f},"
                f"{diagnostics['link4_yaw_deg']:+.1f})deg "
                f"base_yaw={diagnostics['base_yaw_deg']:+.1f}deg "
                f"link4-base={diagnostics['link4_relative_base_yaw_deg']:+.1f}deg "
                f"target-link4={diagnostics['target_link4_yaw_error_deg']:+.1f}deg")
        print(f"[REAL21D] gate={gate} fsm={fsm} targets_ready={targets_ready} "
              f"odom={pose}/{self.age('odom', now)} "
              f"joints_age={self.age('joints', now)} grippers=({grippers}) "
              f"base_raw={raw_velocity} base_sent={velocity}/"
              f"{self.age('base_cmd', now)} base_motion={base_motion} "
              f"torso={torso} EE({' '.join(errors)}) {body_orientation}", flush=True)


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
