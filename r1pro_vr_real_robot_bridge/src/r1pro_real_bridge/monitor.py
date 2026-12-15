"""Low-rate status monitor for the real-robot bridge."""

import math
import os
import time

from geometry_msgs.msg import Pose, PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, String
from teleoperation_msg_ros2.msg import VrPose

from .ros_runtime import run_node
from .core import (FIXED_JOINT_COMMAND, UPPER_STATUS_GROUPS, MODEL_JOINT_NAMES, VrHeadMotionTracker,
                   from_topic_hardware_command, positions_in_name_order)


TORSO_NAMES = tuple(f"torso_joint{i}" for i in range(1, 5))
LEFT_NAMES = tuple(f"left_joint{i}" for i in range(1, 8))
RIGHT_NAMES = tuple(f"right_joint{i}" for i in range(1, 8))
SAFETY_QOS = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def canonical_joint_name(name):
    """Map official R1 Pro command names to the planning-model names."""
    return str(name).replace("left_arm_joint", "left_joint").replace(
        "right_arm_joint", "right_joint")


def named_values(names, values, fallback_names=()):
    """Return finite values by joint name, using known order when HDAS groups names."""
    values = list(values)
    names = list(names)
    if len(names) != len(values):
        names = list(fallback_names)
    if len(names) != len(values):
        return {}
    return {
        canonical_joint_name(name): float(value)
        for name, value in zip(names, values)
        if math.isfinite(float(value))
    }


def joint_tracking_snapshot(commands, measured, velocities=None, efforts=None):
    """Describe the largest absolute position tracking error."""
    commands = {canonical_joint_name(k): v for k, v in commands.items()}
    measured = {canonical_joint_name(k): v for k, v in measured.items()}
    velocities = {
        canonical_joint_name(k): v for k, v in (velocities or {}).items()}
    efforts = {canonical_joint_name(k): v for k, v in (efforts or {}).items()}
    common = sorted(set(commands).intersection(measured))
    if not common:
        return None
    joint = max(common, key=lambda name: abs(commands[name] - measured[name]))
    error = commands[joint] - measured[joint]
    return {
        "joint": joint,
        "command_rad": commands[joint],
        "measured_rad": measured[joint],
        "error_rad": error,
        "error_deg": math.degrees(error),
        "velocity_rad_s": velocities.get(joint),
        "effort": efforts.get(joint),
        "count": len(common),
    }


class JointStallMonitor:
    """Stateful, observation-only detector for sustained following-error stalls."""

    def __init__(self, error_threshold_deg, velocity_threshold_rad_s,
                 duration_sec):
        self.error_threshold_rad = math.radians(float(error_threshold_deg))
        self.velocity_threshold_rad_s = float(velocity_threshold_rad_s)
        self.duration_sec = float(duration_sec)
        self.started = {}

    def update(self, commands, measured, velocities, now):
        active = set()
        events = []
        for joint in set(commands).intersection(measured).intersection(velocities):
            error = commands[joint] - measured[joint]
            velocity = velocities[joint]
            if (abs(error) >= self.error_threshold_rad and
                    abs(velocity) <= self.velocity_threshold_rad_s):
                active.add(joint)
                self.started.setdefault(joint, now)
                duration = now - self.started[joint]
                if duration >= self.duration_sec:
                    events.append({
                        "joint": joint,
                        "error_rad": error,
                        "error_deg": math.degrees(error),
                        "velocity_rad_s": velocity,
                        "duration_sec": duration,
                    })
        for joint in set(self.started).difference(active):
            del self.started[joint]
        if not events:
            return None
        return max(events, key=lambda item: abs(item["error_rad"]))


def summarize_feedback_status(message):
    name = getattr(message, "name_id", "unknown") or "unknown"
    errors = [error for error in getattr(message, "errors", ())
              if int(getattr(error, "error_code", 0)) != 0]
    if not errors:
        return f"{name}:OK"
    details = []
    for error in errors:
        descriptions = list(getattr(error, "error_description", ()))
        description = "|".join(descriptions) if descriptions else "no-description"
        details.append(
            f"{getattr(error, 'name', '?')}:{getattr(error, 'error_code', '?')}:"
            f"{description}")
    return f"{name}:" + ",".join(details)


def summarize_motor_temperature(message):
    mos = list(getattr(message, "most_temps", ()))
    winding = list(getattr(message, "winding_temps", ()))
    mos_text = "--" if not mos else f"{max(mos)}C"
    winding_text = "--" if not winding else f"{max(winding)}C"
    return f"mos_max={mos_text} winding_max={winding_text}"


def summarize_fault_message(message):
    if hasattr(message, "data"):
        return str(message.data)
    fields = []
    slots = getattr(message, "__slots__", ())
    for slot in slots:
        name = slot.lstrip("_")
        if name == "header":
            continue
        fields.append(f"{name}={getattr(message, name, '--')}")
    if not fields:
        for name in ("code", "error_code", "description", "message"):
            if hasattr(message, name):
                fields.append(f"{name}={getattr(message, name)}")
    return " ".join(fields)[:300] if fields else repr(message)[:300]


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


def base_command_diagnostic_text(raw, sent, motion, raw_age, sent_age):
    """Format OCS2 raw base output beside the command sent to the robot."""
    raw_text = "--" if raw is None else (
        f"({raw[0]:+.3f},{raw[1]:+.3f},{raw[2]:+.3f})")
    sent_text = "--" if sent is None else (
        f"({sent[0]:+.3f},{sent[1]:+.3f},{sent[2]:+.3f})")
    return (
        f"[OCS2_BASE] raw={raw_text}/{raw_age} "
        f"sent={sent_text}/{sent_age} motion={motion}"
    )


class Monitor(Node):
    def __init__(self):
        super().__init__("r1pro_real_bridge_monitor")
        self.declare_parameter("fixed_base", False)
        self.fixed_base = bool(self.get_parameter("fixed_base").value)
        self.status_groups = UPPER_STATUS_GROUPS if self.fixed_base else UPPER_STATUS_GROUPS + ("chassis",)
        self.values = {}
        self.stamps = {}
        self.joint_commands = {}
        self.ocs_joint_commands = {}
        self.joint_measured = {}
        self.joint_velocities = {}
        self.joint_efforts = {}
        self.command_groups = {}
        self.feedback_groups = {}
        self.health_topics_reported = False
        self.fault_subscription = None
        self.fault_type = None
        self.vr_head_tracker = VrHeadMotionTracker()
        self.latest_vr_head = None
        self.stall_freshness_sec = float(os.environ.get(
            "R1PRO_MONITOR_FRESHNESS_SEC", "0.30"))
        self.stall_monitor = JointStallMonitor(
            float(os.environ.get("R1PRO_STALL_ERROR_DEG", "5.0")),
            float(os.environ.get("R1PRO_STALL_VELOCITY_RAD_S", "0.02")),
            float(os.environ.get("R1PRO_STALL_DURATION_SEC", "1.0")))
        if not self.fixed_base:
            self.create_subscription(Odometry, "/r1pro/real/odom",
                                     lambda m: self.store("odom", m), 10)
        self.create_subscription(JointState, "/r1pro/real/joint_states",
                                 self.normalized_joint_cb, 10)
        command_port = FIXED_JOINT_COMMAND if self.fixed_base else "/isaac/joint_command"
        self.create_subscription(JointState, command_port,
                                 self.ocs_joint_command_cb, 10)
        self.create_subscription(VrPose, "/vr_pose", self.vr_cb, 10)
        command_topics = {
            "torso": ("/motion_target/target_joint_state_torso", TORSO_NAMES),
            "left": ("/motion_target/target_joint_state_arm_left", LEFT_NAMES),
            "right": ("/motion_target/target_joint_state_arm_right", RIGHT_NAMES),
        }
        feedback_topics = {
            "torso": ("/hdas/feedback_torso", TORSO_NAMES),
            "left": ("/hdas/feedback_arm_left", LEFT_NAMES),
            "right": ("/hdas/feedback_arm_right", RIGHT_NAMES),
        }
        for group, (topic, names) in command_topics.items():
            self.create_subscription(
                JointState, topic,
                lambda m, g=group, n=names: self.command_joint_cb(g, n, m), 10)
        for group, (topic, names) in feedback_topics.items():
            self.create_subscription(
                JointState, topic,
                lambda m, g=group, n=names: self.feedback_joint_cb(g, n, m),
                qos_profile_sensor_data)
        if not self.fixed_base:
            self.create_subscription(TwistStamped, "/motion_target/target_speed_chassis",
                                     lambda m: self.store("base_cmd", m), 10)
            self.create_subscription(Twist, "/cmd_vel",
                                     lambda m: self.store("base_raw", m), 10)
            self.create_subscription(String, "/r1pro/real/base_motion_state",
                                     lambda m: self.store("base_motion", m), 10)
        self.create_subscription(String, "/r1pro/real/body_gate_state",
                                 lambda m: self.store("body_gate", m), 10)
        self.create_subscription(String, "/r1pro/real/gate_state",
                                 lambda m: self.store("gate", m), 10)
        for key, topic in (
                ("safety_state", "/r1pro/real/safety/state"),
                ("safety_reason", "/r1pro/real/safety/reason"),
                ("pause_request", "/r1pro/real/safety/pause_request"),
                ("stop_request", "/r1pro/real/safety/stop_request")):
            self.create_subscription(
                String, topic, lambda m, name=key: self.store(name, m),
                SAFETY_QOS)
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
        self.health_message_support = self.create_optional_health_subscriptions()
        self.create_timer(2.0, self.discover_fault_topic)
        self.create_timer(0.5, self.report)

    def discover_fault_topic(self):
        if self.fault_subscription is not None:
            return
        topic_types = dict(self.get_topic_names_and_types())
        type_names = topic_types.get("/fault_code/hdas", ())
        if not type_names:
            self.fault_type = "--"
            return
        self.fault_type = type_names[0]
        try:
            from rosidl_runtime_py.utilities import get_message
            message_type = get_message(self.fault_type)
            self.fault_subscription = self.create_subscription(
                message_type, "/fault_code/hdas",
                lambda m: self.store("fault_hdas", m), qos_profile_sensor_data)
            self.get_logger().info(
                f"Monitoring /fault_code/hdas as {self.fault_type}")
        except Exception as error:  # vendor type support may be absent on x86
            if not self.health_topics_reported:
                self.get_logger().warning(
                    f"Cannot decode /fault_code/hdas ({self.fault_type}): {error}")
                self.health_topics_reported = True

    def create_optional_health_subscriptions(self):
        """Subscribe to vendor health messages when x86 type support is installed."""
        try:
            from hdas_msg.msg import FeedbackStatus, MotorTemp
        except Exception as error:  # vendor type support may be absent on x86
            self.get_logger().warning(
                "hdas_msg unavailable locally; status/temperature payloads cannot "
                f"be decoded ({error}). Joint stall diagnostics remain active.")
            return False
        for group in self.status_groups:
            self.create_subscription(
                FeedbackStatus, f"/hdas/feedback_status_{group}",
                lambda m, g=group: self.store(f"status_{g}", m),
                qos_profile_sensor_data)
        for side in ("left", "right"):
            self.create_subscription(
                MotorTemp, f"/hdas/feedback_arm_temp_{side}",
                lambda m, s=side: self.store(f"temp_{s}", m),
                qos_profile_sensor_data)
        return True

    def normalized_joint_cb(self, message):
        self.store("joints", message)
        self.joint_measured = named_values(message.name, message.position)

    def ocs_joint_command_cb(self, message):
        try:
            ordered = positions_in_name_order(
                message.name, message.position, MODEL_JOINT_NAMES)
            positions = from_topic_hardware_command(ordered)
            self.ocs_joint_commands = dict(zip(MODEL_JOINT_NAMES, positions))
            self.store("ocs_joint_command", message)
        except ValueError as error:
            self.get_logger().error(
                f"Invalid OCS2 joint command in monitor: {error}",
                throttle_duration_sec=1.0)

    def vr_cb(self, message):
        try:
            self.latest_vr_head = self.vr_head_tracker.update(
                message.head_position, message.head_quaternion,
                message.control_mode)
            self.store("vr_pose", message)
        except ValueError as error:
            self.get_logger().error(
                f"Invalid VR head pose in monitor: {error}",
                throttle_duration_sec=1.0)

    def command_joint_cb(self, group, fallback_names, message):
        values = named_values(message.name, message.position, fallback_names)
        self.command_groups[group] = values
        self.joint_commands.update(values)
        self.store(f"command_{group}", message)

    def feedback_joint_cb(self, group, fallback_names, message):
        positions = named_values(message.name, message.position, fallback_names)
        velocities = named_values(message.name, message.velocity, fallback_names)
        efforts = named_values(message.name, message.effort, fallback_names)
        self.feedback_groups[group] = positions
        self.joint_measured.update(positions)
        self.joint_velocities.update(velocities)
        self.joint_efforts.update(efforts)
        self.store(f"feedback_{group}", message)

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
        if (self.fixed_base or odom is not None) and body_current is not None and body_target is not None:
            diagnostics = body_orientation_diagnostics(
                (0., 0., 0., 1.) if self.fixed_base else quaternion_tuple(odom.pose.pose.orientation),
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
        label = "REAL18D" if self.fixed_base else "REAL21D"
        base_text = "" if self.fixed_base else (
            f"odom={pose}/{self.age('odom', now)} "
            f"base_raw={raw_velocity} base_sent={velocity}/"
            f"{self.age('base_cmd', now)} base_motion={base_motion} ")
        print(f"[{label}] gate={gate} fsm={fsm} targets_ready={targets_ready} "
              f"joints_age={self.age('joints', now)} grippers=({grippers}) {base_text}"
              f"torso={torso} EE({' '.join(errors)}) {body_orientation}", flush=True)
        body_gate = getattr(self.values.get("body_gate"), "data", "--")
        print(f"[BODY_GATE] {body_gate}/{self.age('body_gate', now)}", flush=True)
        safety_state = getattr(
            self.values.get("safety_state"), "data", "--")
        safety_reason = getattr(
            self.values.get("safety_reason"), "data", "--")
        pause_request = getattr(
            self.values.get("pause_request"), "data", "--")
        stop_request = getattr(
            self.values.get("stop_request"), "data", "--")
        safety_text = (
            f"[SAFETY] state={safety_state} reason={safety_reason} "
            f"pause_request={pause_request} stop_request={stop_request}")
        if safety_state == "STOPPED_LATCHED":
            safety_text = f"\033[91m{safety_text}\033[0m"
        elif safety_state in ("PAUSED", "REARMING", "RESETTING"):
            safety_text = f"\033[93m{safety_text}\033[0m"
        print(safety_text, flush=True)
        if not self.fixed_base:
            raw_values = None if raw is None else (
                raw.linear.x, raw.linear.y, raw.angular.z)
            sent_values = None if cmd is None else (
                cmd.twist.linear.x, cmd.twist.linear.y, cmd.twist.angular.z)
            print(base_command_diagnostic_text(
                raw_values, sent_values, base_motion,
                self.age("base_raw", now), self.age("base_cmd", now)), flush=True)

        tracking = joint_tracking_snapshot(
            self.joint_commands, self.joint_measured,
            self.joint_velocities, self.joint_efforts)
        if tracking is None:
            tracking_text = "tracking=--"
        else:
            velocity_text = ("--" if tracking["velocity_rad_s"] is None else
                             f"{tracking['velocity_rad_s']:+.3f}rad/s")
            effort_text = ("--" if tracking["effort"] is None else
                           f"{tracking['effort']:+.3f}")
            tracking_text = (
                f"tracking={tracking['count']}/18 max={tracking['joint']} "
                f"cmd={tracking['command_rad']:+.3f} measured="
                f"{tracking['measured_rad']:+.3f} "
                f"error={tracking['error_deg']:+.2f}deg velocity={velocity_text} "
                f"effort={effort_text}")
        ocs_tracking = joint_tracking_snapshot(
            self.ocs_joint_commands, self.joint_measured,
            self.joint_velocities, self.joint_efforts)
        if ocs_tracking is None:
            ocs_text = "ocs=--"
        else:
            ocs_text = (
                f"ocs={ocs_tracking['count']}/18 max={ocs_tracking['joint']} "
                f"cmd={ocs_tracking['command_rad']:+.3f} "
                f"error={ocs_tracking['error_deg']:+.2f}deg")

        command_fresh = all(
            name in self.stamps and now - self.stamps[name] <= self.stall_freshness_sec
            for name in ("command_torso", "command_left", "command_right"))
        feedback_fresh = all(
            name in self.stamps and now - self.stamps[name] <= self.stall_freshness_sec
            for name in ("feedback_torso", "feedback_left", "feedback_right"))
        plain_gate = getattr(self.values.get("gate"), "data", "--")
        if plain_gate == "ACTIVE: ready" and command_fresh and feedback_fresh:
            stall = self.stall_monitor.update(
                self.joint_commands, self.joint_measured,
                self.joint_velocities, now)
        else:
            self.stall_monitor.update({}, {}, {}, now)
            stall = None
        stall_text = "stall=clear"
        if stall is not None:
            stall_text = (
                "\033[91mSTALL_SUSPECTED "
                f"joint={stall['joint']} error={stall['error_deg']:+.2f}deg "
                f"velocity={stall['velocity_rad_s']:+.3f}rad/s "
                f"duration={stall['duration_sec']:.2f}s (monitor-only)\033[0m")

        status_items = []
        if self.health_message_support:
            for group in self.status_groups:
                message = self.values.get(f"status_{group}")
                status_items.append(
                    f"{group}=--" if message is None else
                    summarize_feedback_status(message))
            temperatures = []
            for side in ("left", "right"):
                message = self.values.get(f"temp_{side}")
                temperatures.append(
                    f"{side}=--" if message is None else
                    f"{side}={summarize_motor_temperature(message)}")
            health_text = (f"status=({' '.join(status_items)}) "
                           f"temp=({' '.join(temperatures)})")
        else:
            health_text = "status/temp=unavailable(hdas_msg missing locally)"
        fault = self.values.get("fault_hdas")
        fault_text = (f"fault_hdas={summarize_fault_message(fault)}" if fault else
                      f"fault_hdas=--(type={self.fault_type or '--'})")

        actual_twist = "--" if odom is None else (
            f"({odom.twist.twist.linear.x:+.3f},"
            f"{odom.twist.twist.linear.y:+.3f},"
            f"{odom.twist.twist.angular.z:+.3f})")
        source_ages = " ".join(
            f"{group}=cmd:{self.age(f'command_{group}', now)}/"
            f"fb:{self.age(f'feedback_{group}', now)}"
            for group in ("torso", "left", "right"))
        twist_text = "" if self.fixed_base else f"base_actual={actual_twist} "
        print(f"[HEALTH] {tracking_text} {ocs_text} {stall_text} "
              f"{twist_text}ages=({source_ages}) {health_text} "
              f"{fault_text}",
              flush=True)
        if self.latest_vr_head is None:
            vr_text = "pose=-- delta=--"
        else:
            head = self.latest_vr_head
            position = ",".join(f"{value:+.3f}" for value in head["position"])
            quaternion = ",".join(
                f"{value:+.3f}" for value in head["quaternion"])
            if head["delta_position"] is None:
                delta_text = "--"
                rpy_text = "--"
            else:
                delta_text = ",".join(
                    f"{value:+.3f}" for value in head["delta_position"])
                rpy_text = ",".join(
                    f"{math.degrees(value):+.1f}"
                    for value in head["delta_rpy_rad"])
            vr_text = (
                f"mode={head['control_mode']} pos=({position}) quat=({quaternion}) "
                f"delta_pos=({delta_text}) delta_rpy=({rpy_text})deg")
        print(f"[VR] {vr_text} age={self.age('vr_pose', now)}", flush=True)


def main():
    run_node(Monitor)


if __name__ == "__main__":
    main()
