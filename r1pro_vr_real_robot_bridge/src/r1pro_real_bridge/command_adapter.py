"""Gate and translate unchanged OCS2 outputs to official R1 Pro commands."""

import copy
import math
import time
from dataclasses import asdict

from geometry_msgs.msg import Twist, TwistStamped
from hdas_msg.msg import FeedbackStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, String
from teleoperation_msg_ros2.msg import VrPose

from .ros_runtime import run_node
from .core import (BaseMotionHysteresis, DisconnectButtonController,
                   FIXED_JOINT_COMMAND, UPPER_STATUS_GROUPS,
                   FreshnessPolicy, HardwareBlockageLatch,
                   JointStepGuard,
                   MODEL_JOINT_NAMES,
                   OcsRearmGate, RESET_JOINT_POSITIONS, ResetController,
                   apply_joint_step_safety, evaluate_gate,
                   evaluate_vr_mode,
                   from_topic_hardware_command, positions_in_name_order,
                   mode_transition_requires_rearm, ramp_positions,
                   reset_command_seed, runtime_stale_requires_stop,
                   select_command_route, split_model_command,
                   SafetyArbiter, unsupported_mode_requires_stop,
                   vr_freeze_detection_enabled,
                   VrHeadMotionTracker, VrPoseFreezeGuard)
from .safety_history import SafetyHistoryRecorder


FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class RealCommandAdapter(Node):
    def __init__(self):
        super().__init__("r1pro_real_command_adapter")
        self.declare_parameter("fixed_base", False)
        self.fixed_base = bool(self.get_parameter("fixed_base").value)
        self.declare_parameter("motion_enabled", False)
        self.declare_parameter("dry_run", True)
        self.declare_parameter("state_timeout", 0.25)
        self.declare_parameter("command_timeout", 0.15)
        self.declare_parameter("publish_rate_hz", 100.0)
        self.declare_parameter("max_joint_step_deg", 8.0)
        self.declare_parameter("reset_tolerance_deg", 2.0)
        self.declare_parameter("reset_stable_duration_sec", 0.5)
        self.declare_parameter("reset_timeout_sec", 15.0)
        self.declare_parameter("reset_max_speed_deg_s", 20.0)
        self.declare_parameter("ocs_rearm_settle_sec", 0.0)
        if not self.fixed_base:
            self.declare_parameter("base_release_linear_mps", 0.070)
            self.declare_parameter("base_release_angular_rps", 0.08)
            self.declare_parameter("base_release_duration_sec", 0.10)
            self.declare_parameter("base_stop_linear_mps", 0.060)
            self.declare_parameter("base_stop_angular_rps", 0.050)
            self.declare_parameter("base_stop_duration_sec", 0.15)
        self.declare_parameter("safety_history_sec", 10.0)
        self.declare_parameter("safety_log_dir", "logs/safety")
        self.motion_enabled = bool(self.get_parameter("motion_enabled").value)
        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.policy = FreshnessPolicy(
            float(self.get_parameter("state_timeout").value),
            float(self.get_parameter("command_timeout").value), fixed_base=self.fixed_base)
        rate = float(self.get_parameter("publish_rate_hz").value)
        self.safety_history = SafetyHistoryRecorder(
            str(self.get_parameter("safety_log_dir").value),
            float(self.get_parameter("safety_history_sec").value), rate)
        self.joint_step_guard = JointStepGuard(
            float(self.get_parameter("max_joint_step_deg").value))
        self.reset_controller = ResetController(
            float(self.get_parameter("reset_tolerance_deg").value),
            float(self.get_parameter("reset_stable_duration_sec").value),
            float(self.get_parameter("reset_timeout_sec").value))
        self.reset_max_speed_rad_s = math.radians(
            float(self.get_parameter("reset_max_speed_deg_s").value))
        self.ocs_rearm = OcsRearmGate(
            float(self.get_parameter("ocs_rearm_settle_sec").value))
        if not self.fixed_base:
            self.base_motion_filter = BaseMotionHysteresis(
                release_linear_mps=float(
                    self.get_parameter("base_release_linear_mps").value),
                release_angular_rps=float(
                    self.get_parameter("base_release_angular_rps").value),
                release_duration_sec=float(
                    self.get_parameter("base_release_duration_sec").value),
                stop_linear_mps=float(
                    self.get_parameter("base_stop_linear_mps").value),
                stop_angular_rps=float(
                    self.get_parameter("base_stop_angular_rps").value),
                stop_duration_sec=float(
                    self.get_parameter("base_stop_duration_sec").value))
        self.state_stamps = {}
        self.command_stamps = {}
        self.fsm_state = None
        self.latest_measured = None
        self.hold_reference = None
        self.latest_command = None
        self.latest_base = Twist()
        self.last_sent_upper = None
        self.last_sent_base = [0.0, 0.0, 0.0]
        self.control_mode = None
        self.targets_ready = False
        self.reset_command = None
        self.last_reset_command_at = None
        self.last_fsm_command = None
        self.last_fsm_command_at = None
        self.last_gate = None
        self.last_base_motion_state = None
        self.last_base_motion_state_at = None
        self.tick = 0
        self.hardware_blockage = HardwareBlockageLatch()
        self.safety_arbiter = SafetyArbiter()
        self.disconnect_buttons = DisconnectButtonController()
        self.vr_pose_freeze_guard = VrPoseFreezeGuard()
        self.vr_head_tracker = VrHeadMotionTracker()
        self.latest_vr_head = None
        self.raw_feedback = {
            group: {"position": [], "velocity": [], "effort": []}
            for group in ("torso", "left", "right")}

        if not self.fixed_base:
            self.base_pub = self.create_publisher(
                TwistStamped, "/motion_target/target_speed_chassis", 10)
        self.torso_pub = self.create_publisher(
            JointState, "/motion_target/target_joint_state_torso", 10)
        self.left_pub = self.create_publisher(
            JointState, "/motion_target/target_joint_state_arm_left", 10)
        self.right_pub = self.create_publisher(
            JointState, "/motion_target/target_joint_state_arm_right", 10)
        self.gate_pub = self.create_publisher(String, "/r1pro/real/gate_state", 1)
        self.ocs2_emergency_stop_pub = self.create_publisher(
            Bool, "/r1pro/real/ocs2_emergency_stop", FSM_QOS)
        self.operator_pause_pub = self.create_publisher(
            Bool, "/r1pro/real/operator_pause", FSM_QOS)
        self.pause_request_pub = self.create_publisher(
            String, "/r1pro/real/safety/pause_request", FSM_QOS)
        self.stop_request_pub = self.create_publisher(
            String, "/r1pro/real/safety/stop_request", FSM_QOS)
        self.safety_state_pub = self.create_publisher(
            String, "/r1pro/real/safety/state", FSM_QOS)
        self.safety_reason_pub = self.create_publisher(
            String, "/r1pro/real/safety/reason", FSM_QOS)
        if not self.fixed_base:
            self.base_motion_state_pub = self.create_publisher(
                String, "/r1pro/real/base_motion_state", 1)
        self.fsm_command_pub = self.create_publisher(Int32, "/fsm_command", 10)
        command_port = FIXED_JOINT_COMMAND if self.fixed_base else "/isaac/joint_command"
        self.create_subscription(JointState, command_port, self.command_cb, 10)
        if not self.fixed_base:
            self.create_subscription(Twist, "/cmd_vel", self.base_cb, 10)
        self.create_subscription(JointState, "/r1pro/real/joint_states", self.measured_cb, 10)
        self.create_subscription(Bool, "/r1pro/real/state_ready", self.ready_cb, 10)
        self.create_subscription(Int32, "/fsm_state", self.fsm_cb, FSM_QOS)
        self.create_subscription(VrPose, "/vr_pose", self.vr_cb, 10)
        self.create_subscription(
            Bool, "/r1pro/real/vr_targets_ready", self.targets_ready_cb,
            FSM_QOS)
        self.create_subscription(
            String, "/r1pro/real/safety/pause_request",
            self.pause_request_cb, FSM_QOS)
        self.create_subscription(
            String, "/r1pro/real/safety/stop_request",
            self.stop_request_cb, FSM_QOS)
        groups = UPPER_STATUS_GROUPS if self.fixed_base else UPPER_STATUS_GROUPS + ("chassis",)
        for component in groups:
            self.create_subscription(
                FeedbackStatus, f"/hdas/feedback_status_{component}",
                lambda msg, name=component: self.hardware_status_cb(name, msg),
                qos_profile_sensor_data)
        for group, topic in (
                ("torso", "/hdas/feedback_torso"),
                ("left", "/hdas/feedback_arm_left"),
                ("right", "/hdas/feedback_arm_right")):
            self.create_subscription(
                JointState, topic,
                lambda msg, name=group: self.raw_feedback_cb(name, msg),
                qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.publish_commands)
        self.publish_safety_status()

    def raw_feedback_cb(self, group, message):
        self.raw_feedback[group] = {
            "position": list(message.position),
            "velocity": list(message.velocity),
            "effort": list(message.effort),
        }

    def hardware_status_cb(self, component, message):
        was_latched = self.hardware_blockage.latched
        for error in message.errors:
            event = self.hardware_blockage.observe(
                component, error.name, error.error_code,
                error.error_description, time.monotonic())
            if event is not None:
                break
        if self.hardware_blockage.latched and not was_latched:
            event = self.hardware_blockage.event
            descriptions = "|".join(event.descriptions)
            if not descriptions:
                descriptions = {
                    8192: "BOARD_OVER_TEMPERATURE",
                    HardwareBlockageLatch.BLOCKAGE_ERROR_BIT: "BLOCKAGE_PROTECTION",
                }.get(event.error_code, "UNSPECIFIED")
            log_message = (
                "\033[91m[HARDWARE ERROR] PERMANENT HOLD LATCHED: "
                f"component={event.component} joint={event.joint} "
                f"error_code={event.error_code} description={descriptions}; "
                "OCS2 FSM=2 requested, measured upper-body hold "
                "selected. Restart the real bridge only after inspecting and "
                "clearing the physical/driver fault.\033[0m")
            reason = (
                f"hardware_error:{event.component}:{event.joint}:"
                f"{event.error_code}:{descriptions}")
            self.request_safety_stop(
                reason, time.monotonic(), log_message=log_message,
                event=asdict(event))
            self.get_logger().fatal(
                "\033[91m[HARDWARE ERROR] OCS2 emergency-stop request "
                "published; the OCS2 supervisor must terminate its complete "
                "process group.\033[0m")

    def record_safety_snapshot(self, now):
        command = None if self.latest_command is None else list(self.latest_command)
        measured = None if self.latest_measured is None else list(self.latest_measured)
        errors = None
        if command is not None and measured is not None:
            errors = [target - actual for target, actual in zip(command, measured)]
        snapshot = {
            "monotonic_sec": float(now),
            "wall_time_sec": time.time(),
            "fsm_state": self.fsm_state,
            "control_mode": self.control_mode,
            "targets_ready": self.targets_ready,
            "gate": None if self.last_gate is None else list(self.last_gate),
            "joint_names": list(MODEL_JOINT_NAMES),
            "joint_command_rad": command,
            "joint_sent_rad": (None if self.last_sent_upper is None else
                               list(self.last_sent_upper)),
            "joint_measured_rad": measured,
            "joint_error_rad": errors,
            "raw_feedback": copy.deepcopy(self.raw_feedback),
            "vr_head": self.latest_vr_head,
        }
        if not self.fixed_base:
            snapshot.update(
                base_raw=[self.latest_base.linear.x, self.latest_base.linear.y, self.latest_base.angular.z],
                base_sent=list(self.last_sent_base),
                base_motion_state=self.base_motion_filter.state)
        self.safety_history.append(snapshot)

    def command_cb(self, msg):
        try:
            ordered = positions_in_name_order(msg.name, msg.position, MODEL_JOINT_NAMES)
            self.latest_command = from_topic_hardware_command(ordered)
            self.command_stamps["joints"] = time.monotonic()
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=1.0)

    def base_cb(self, msg):
        if self.fixed_base:
            return
        self.latest_base = msg
        self.command_stamps["base"] = time.monotonic()

    def measured_cb(self, msg):
        try:
            self.latest_measured = positions_in_name_order(
                msg.name, msg.position, MODEL_JOINT_NAMES)
            if self.joint_step_guard.reference is None:
                self.joint_step_guard.reset(self.latest_measured)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=1.0)

    def ready_cb(self, msg):
        now = time.monotonic()
        if msg.data:
            for name in self.policy.state_names:
                self.state_stamps[name] = now
        else:
            self.state_stamps.clear()

    def fsm_cb(self, msg):
        new_state = int(msg.data)
        self.ocs_rearm.observe_fsm(new_state, time.monotonic())
        if self.safety_arbiter.stopped:
            self.fsm_state = new_state
            return
        reset = self.joint_step_guard.update_fsm(new_state, self.latest_measured)
        if reset and new_state == 3:
            self.get_logger().info(
                "Joint-step safety reinitialized from latest measured pose; "
                f"{self.joint_step_guard.max_step_deg:g}-degree latch cleared")
        self.fsm_state = new_state

    def vr_cb(self, msg):
        now = time.monotonic()
        new_mode = int(msg.control_mode)
        paused, pause_toggled, shutdown_requested = self.disconnect_buttons.update(
            msg.left_disconnect_pressed, msg.right_disconnect_pressed,
            enabled=(new_mode == 0))
        if shutdown_requested and not self.safety_arbiter.stopped:
            self.request_safety_stop(
                "operator_ocs_shutdown", now,
                "\033[91m[OPERATOR STOP] right_disconnect_pressed rising edge: "
                "OCS2 termination requested; measured upper-body HOLD "
                "remains latched until the process is manually restarted.\033[0m")
        elif pause_toggled and not self.safety_arbiter.stopped:
            if paused:
                self.request_safety_pause("left_disconnect", now)
                self.get_logger().warning(
                    "\033[93m[OPERATOR PAUSE] left_disconnect_pressed rising edge: "
                    "OCS2 switched to HOLD; measured upper-body pose "
                    "will be published continuously.\033[0m")
            else:
                self.request_safety_resume("left_disconnect", now)
                self.get_logger().info(
                    "\033[92m[OPERATOR RESUME] second left_disconnect_pressed "
                    "rising edge: requesting fresh three-target anchors and a fresh "
                    "OCS2 session before command forwarding resumes.\033[0m")
        if not vr_freeze_detection_enabled(
                new_mode, self.targets_ready,
                self.safety_arbiter.paused, self.safety_arbiter.stopped):
            self.vr_pose_freeze_guard.reset()
        else:
            head_pose = tuple(msg.head_position) + tuple(msg.head_quaternion)
            left_pose = tuple(msg.left_position) + tuple(msg.left_quaternion)
            right_pose = tuple(msg.right_position) + tuple(msg.right_quaternion)
            freeze = self.vr_pose_freeze_guard.observe(
                head_pose, left_pose, right_pose)
            if freeze is not None:
                pose_text = ", ".join(f"{value:+.9f}" for value in freeze.pose)
                reason = f"vr_pose_frozen:{freeze.source}"
                self.request_safety_stop(
                    reason, now,
                    "\033[91m[VR TRACKING FAILURE] BOTH HANDS REPORTED THE "
                    "INVALID ZERO-POSE SENTINEL FOR THREE FRAMES: "
                    f"source={freeze.source} pose=[{pose_text}] reason={reason}; "
                    "OCS2 termination requested, measured upper-body HOLD "
                    "latched until manual restart.\033[0m")
        try:
            self.latest_vr_head = self.vr_head_tracker.update(
                msg.head_position, msg.head_quaternion, new_mode)
        except ValueError as error:
            self.get_logger().error(
                f"Invalid VR head pose for safety history: {error}",
                throttle_duration_sec=1.0)
        previous_mode = self.control_mode
        if unsupported_mode_requires_stop(
                self.safety_arbiter.has_run, new_mode):
            self.request_safety_stop(
                f"unsupported_vr_mode:{new_mode}", now,
                "\033[91m[VR MODE SAFETY] Unsupported runtime control mode "
                f"{new_mode}; permanent OCS2 stop requested.\033[0m")
        elif new_mode == 2 and previous_mode != 2:
            self.request_safety_pause("vr_mode_2", now)
        elif previous_mode == 2 and new_mode == 0:
            self.request_safety_resume("vr_mode_0", now)
        elif mode_transition_requires_rearm(previous_mode, new_mode):
            self.begin_safety_rearm(now)
            self.get_logger().info(
                f"VR mode transition {previous_mode}->{new_mode}: OCS2 commanded "
                "to HOLD; a fresh session is required before robot commands reopen")
        mode_rearmed = self.reset_controller.update_mode(new_mode)
        self.control_mode = new_mode
        if mode_rearmed:
            self.begin_safety_rearm(now)
            self.get_logger().info(
                "Reset HOLD cleared by nonzero-to-mode0 transition; waiting for "
                "fresh target handshake and OCS2 session reinitialization")
        self.begin_reset_from_signal(bool(msg.need_reset_to_init), now)

    def begin_reset_from_signal(self, requested, now):
        """Start reset unless a permanent safety stop already owns the system."""
        if self.safety_arbiter.stopped:
            return False
        if not self.reset_controller.update_request(bool(requested), now):
            return False
        # Reset is an intentional motion trajectory, so it must not inherit a
        # fixed pose captured by an earlier recoverable pause.
        self.hold_reference = None
        self.safety_arbiter.begin_reset()
        self.publish_safety_status()
        self.ocs_rearm.begin(self.fsm_state, now)
        self.reset_command = reset_command_seed(self.latest_measured)
        self.last_reset_command_at = now
        self.publish_fsm_command(2, now, force=True)
        self.get_logger().warning(
            "\033[93m[RESET] need_reset_to_init rising edge: entering exclusive "
            "RESETTING; OCS2 switched to HOLD, OCS2 commands blocked, "
            f"reset ramp={math.degrees(self.reset_max_speed_rad_s):g} "
            "deg/s\033[0m")
        return True

    def publish_operator_pause(self, paused):
        msg = Bool()
        msg.data = bool(paused)
        self.operator_pause_pub.publish(msg)

    @staticmethod
    def string_message(value):
        msg = String()
        msg.data = str(value)
        return msg

    def publish_safety_status(self):
        self.safety_state_pub.publish(
            self.string_message(self.safety_arbiter.state))
        self.safety_reason_pub.publish(
            self.string_message(self.safety_arbiter.reason))

    def request_safety_pause(self, source, now, *, emit_request=True):
        source = str(source)
        if emit_request:
            self.pause_request_pub.publish(
                self.string_message(f"PAUSE:{source}"))
        decision = self.safety_arbiter.request_pause(source)
        self.publish_safety_status()
        if decision.changed:
            self.latch_hold_reference(refresh=True)
            self.targets_ready = False
            self.vr_pose_freeze_guard.reset()
            self.publish_operator_pause(True)
            self.publish_fsm_command(2, now, force=True)
            self.publish_measured_hold(now, f"paused:{source}")
        return decision

    def request_safety_resume(self, source, now, *, emit_request=True):
        source = str(source)
        if emit_request:
            self.pause_request_pub.publish(
                self.string_message(f"RESUME:{source}"))
        decision = self.safety_arbiter.request_resume(source)
        self.publish_safety_status()
        if decision.changed and decision.state == SafetyArbiter.REARMING:
            self.apply_rearm_side_effects(now)
        return decision

    def apply_rearm_side_effects(self, now):
        # Resume always starts from the latest real state through a fresh
        # target anchor and OCS2 session, not from the old paused policy.
        self.hold_reference = None
        self.targets_ready = False
        self.vr_pose_freeze_guard.reset()
        self.ocs_rearm.begin(getattr(self, "fsm_state", None), now)
        self.publish_operator_pause(False)
        self.publish_fsm_command(2, now, force=True)

    def begin_safety_rearm(self, now):
        decision = self.safety_arbiter.begin_rearm()
        self.publish_safety_status()
        if decision.changed or decision.state == SafetyArbiter.REARMING:
            self.apply_rearm_side_effects(now)
        return decision

    def request_safety_stop(self, reason, now, log_message=None, *,
                            emit_request=True, event=None):
        reason = str(reason)
        decision = self.safety_arbiter.request_stop(reason)
        if emit_request:
            self.stop_request_pub.publish(self.string_message(reason))
        self.publish_safety_status()
        if not decision.entered_stop:
            return decision
        self.latch_hold_reference(refresh=True)
        self.targets_ready = False
        self.vr_pose_freeze_guard.reset()
        self.publish_operator_pause(True)
        self.publish_fsm_command(2, now, force=True)
        # Command inhibition and supervisor shutdown must precede any file I/O.
        self.ocs2_emergency_stop_pub.publish(Bool(data=True))
        self.publish_measured_hold(now, self.safety_arbiter.reason)
        if log_message:
            self.get_logger().fatal(log_message)
        if hasattr(self, "safety_history"):
            event_data = ({"reason": reason, "stamp_monotonic": float(now)}
                          if event is None else event)
            try:
                dump_path = self.safety_history.dump(event_data)
            except (OSError, TypeError, ValueError) as error:
                self.get_logger().fatal(
                    f"\033[91m[SAFETY STOP] Cannot save pre-fault history: "
                    f"{error}. STOP remains latched.\033[0m")
            else:
                self.get_logger().fatal(
                    f"\033[91m[SAFETY STOP] Pre-fault history saved: "
                    f"{dump_path}\033[0m")
        return decision

    def pause_request_cb(self, msg):
        action, separator, source = str(msg.data).partition(":")
        if not separator or action not in ("PAUSE", "RESUME") or not source:
            self.get_logger().error(
                f"Invalid safety pause request: {msg.data!r}")
            return
        allowed_sources = (set(SafetyArbiter.RESUME_SOURCE)
                           if action == "PAUSE"
                           else set(SafetyArbiter.RESUME_SOURCE.values()))
        if source not in allowed_sources:
            self.get_logger().error(
                f"Unsupported recoverable safety {action.lower()} source: "
                f"{source!r}")
            return
        now = time.monotonic()
        try:
            if action == "PAUSE":
                self.request_safety_pause(source, now, emit_request=False)
            else:
                self.request_safety_resume(source, now, emit_request=False)
        except ValueError as error:
            self.get_logger().error(
                f"Rejected safety pause request {msg.data!r}: {error}")

    def stop_request_cb(self, msg):
        reason = str(msg.data).strip()
        if not reason:
            self.get_logger().error("Ignoring empty safety stop request")
            return
        self.request_safety_stop(
            reason, time.monotonic(), emit_request=False)

    def handle_joint_step_violation(self, violation, now):
        reason = (
            f"joint_step:{violation.joint_name}:"
            f"{violation.delta_deg:.3f}deg")
        log_message = (
            "\033[91m[JOINT STEP SAFETY] PERMANENT STOP: "
            f"joint={violation.joint_name} "
            f"reference={violation.previous:+.6f} rad "
            f"command={violation.current:+.6f} rad "
            f"delta={violation.delta_deg:.3f} deg "
            f"threshold={violation.threshold_deg:.3f} deg reason={reason}; "
            "complete torso+left+right frame rejected, measured-position HOLD "
            "selected. Manual process restart is required.\033[0m")
        return self.request_safety_stop(
            reason, now, log_message=log_message)

    def targets_ready_cb(self, msg):
        if self.safety_arbiter.stopped:
            self.targets_ready = False
            return
        was_ready = self.targets_ready
        self.targets_ready = bool(msg.data)
        if self.targets_ready and not was_ready:
            if (self.latest_measured is not None and not self.joint_step_guard.latched
                    and not self.ocs_rearm.blocks_commands):
                self.joint_step_guard.reset(self.latest_measured)
                self.get_logger().info(
                    "VR targets_ready=true received; joint-step reference refreshed "
                    "from latest measured pose and mode gate opened")
            elif self.ocs_rearm.blocks_commands:
                self.get_logger().info(
                    "VR targets_ready=true received; command gate remains closed "
                    "until the first safe command from the fresh OCS2 session")
            else:
                self.get_logger().warning(
                    "VR targets_ready=true received; command gate remains closed by "
                    "the latched joint-step safety guard")

    def publish_fsm_command(self, state, now=None, force=False):
        now = time.monotonic() if now is None else float(now)
        if (not force and self.last_fsm_command == int(state)
                and self.last_fsm_command_at is not None
                and now - self.last_fsm_command_at < 0.1):
            return
        msg = Int32()
        msg.data = int(state)
        self.fsm_command_pub.publish(msg)
        self.last_fsm_command = msg.data
        self.last_fsm_command_at = now

    def joint_message(self, names, positions):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.name = list(names)
        msg.position = list(positions)
        return msg

    def publish_zero_base(self):
        if self.fixed_base:
            return
        self.base_motion_filter.force_stop()
        self.publish_base_motion_state()
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        self.base_pub.publish(msg)
        self.last_sent_base = [0.0, 0.0, 0.0]

    def latch_hold_reference(self, refresh=False):
        """Capture one measured 18D pose and keep it fixed until re-arming."""
        latest_measured = getattr(self, "latest_measured", None)
        hold_reference = getattr(self, "hold_reference", None)
        if latest_measured is not None and (refresh or hold_reference is None):
            hold_reference = tuple(latest_measured)
            self.hold_reference = hold_reference
        return hold_reference

    def publish_measured_hold(self, now, reason, force_fsm=False):
        if force_fsm or self.fsm_state != 2:
            self.publish_fsm_command(2, now, force=force_fsm)
        status = String()
        status.data = f"HOLD:{reason}"
        self.gate_pub.publish(status)
        self.last_gate = ("HOLD", reason)
        if self.dry_run:
            return
        hold_reference = self.latch_hold_reference()
        if hold_reference is not None:
            groups = split_model_command(hold_reference)
            self.torso_pub.publish(self.joint_message(*groups["torso"]))
            self.left_pub.publish(self.joint_message(*groups["left"]))
            self.right_pub.publish(self.joint_message(*groups["right"]))
            self.last_sent_upper = tuple(hold_reference)
        self.publish_zero_base()

    def publish_base_motion_state(self, now=None):
        now = time.monotonic() if now is None else float(now)
        state = self.base_motion_filter.state
        if (state == self.last_base_motion_state
                and self.last_base_motion_state_at is not None
                and now - self.last_base_motion_state_at < 0.5):
            return
        if state != self.last_base_motion_state:
            self.get_logger().info(f"Base-motion hysteresis state={state}")
        msg = String()
        msg.data = state
        self.base_motion_state_pub.publish(msg)
        self.last_base_motion_state = state
        self.last_base_motion_state_at = now

    def publish_commands(self):
        now = time.monotonic()
        self.record_safety_snapshot(now)
        if self.safety_arbiter.stopped:
            self.publish_measured_hold(
                now, self.safety_arbiter.reason)
            return
        if self.safety_arbiter.paused:
            self.publish_measured_hold(
                now, f"paused:{self.safety_arbiter.reason}")
            return
        gate = evaluate_gate(now, self.state_stamps, self.command_stamps,
                             self.fsm_state, self.motion_enabled, self.policy)
        if runtime_stale_requires_stop(
                self.safety_arbiter.has_run,
                self.safety_arbiter.state,
                gate.reason):
            self.request_safety_stop(
                gate.reason, now,
                "\033[91m[FRESHNESS SAFETY] Runtime data became stale: "
                f"{gate.reason}; permanent OCS2 stop requested.\033[0m")
            self.publish_measured_hold(now, self.safety_arbiter.reason)
            return
        previous_reset_state = self.reset_controller.state
        self.reset_controller.update_time(now)
        if self.latest_measured is not None:
            self.reset_controller.update_progress(self.latest_measured, now)
        # Do not open after a fixed delay: while commands are blocked OCS2 can
        # move its predicted state away from the measured robot pose.  Open on
        # the first command generated by the fresh FSM=3 session that is safe
        # relative to the latest measurement.  Unsafe startup frames remain
        # blocked without consuming the runtime joint-step latch.
        initial_command_fresh = self.policy.commands_after(
            self.command_stamps, self.ocs_rearm.fsm3_since)
        initial_violation = None
        initial_command_safe = False
        if (self.ocs_rearm.blocks_commands and initial_command_fresh
                and self.latest_command is not None
                and self.latest_measured is not None
                and gate.state == "ACTIVE"):
            initial_violation = self.joint_step_guard.preview(
                self.latest_command, MODEL_JOINT_NAMES)
            initial_command_safe = initial_violation is None
        if initial_violation is not None:
            self.handle_joint_step_violation(initial_violation, now)
            self.publish_measured_hold(now, self.safety_arbiter.reason)
            return
        ocs_rearmed = self.ocs_rearm.update(
            now, initial_command_safe=initial_command_safe)
        if ocs_rearmed:
            if self.latest_measured is not None:
                self.joint_step_guard.reset(self.latest_measured)
            self.get_logger().info(
                "\033[92m[RESET] First fresh OCS2 command is within the joint-step "
                "limit; reference reinitialized and command gate may open\033[0m")
            self.safety_arbiter.mark_running()
            self.publish_safety_status()
        if self.reset_controller.state != previous_reset_state:
            if self.reset_controller.state == "COMPLETE":
                self.get_logger().info(
                    "\033[92m[RESET] Complete: all 18 joints remained within "
                    f"{self.reset_controller.tolerance_deg:g} degrees for "
                    f"{self.reset_controller.stable_duration_sec:g} seconds; "
                    "waiting for mode leave/re-entry\033[0m")
            elif self.reset_controller.state == "TIMEOUT":
                self.get_logger().error(
                    "\033[91m[RESET] TIMEOUT after "
                    f"{self.reset_controller.timeout_sec:g} seconds; commands remain "
                    "permanently stopped until manual restart\033[0m")
                self.request_safety_stop(
                    "reset_timeout", now,
                    "\033[91m[RESET SAFETY] Reset trajectory timed out; permanent "
                    "OCS2 stop requested.\033[0m")
                self.publish_measured_hold(now, self.safety_arbiter.reason)
                return

        reset_active = self.reset_controller.state == "RESETTING"
        desired_fsm = self.ocs_rearm.desired_fsm(self.targets_ready, reset_active)
        if desired_fsm is not None:
            self.publish_fsm_command(desired_fsm, now)
        mode_gate = evaluate_vr_mode(self.control_mode, self.targets_ready)
        mode_blocks_commands = mode_gate.state != "ACTIVE"
        reset_latch_blocks = self.reset_controller.blocks_ocs
        ocs_rearm_blocks = self.ocs_rearm.blocks_commands
        reset_blocks_commands = reset_latch_blocks or ocs_rearm_blocks
        reset_state_fresh = not gate.reason.startswith("stale_state:")
        reset_can_publish = reset_active and reset_state_fresh and self.motion_enabled
        command_route = select_command_route(
            self.control_mode, self.targets_ready, self.reset_controller.state,
            reset_blocks_commands, reset_can_publish)
        if reset_active and not reset_state_fresh:
            decision = None
            gate_state, gate_reason = "HOLD", "reset_stale_state"
        elif reset_active and not self.motion_enabled:
            decision = None
            gate_state, gate_reason = "HOLD", "reset_motion_disabled"
        elif reset_active:
            decision = None
            gate_state, gate_reason = "RESETTING", "vr_reset"
        elif reset_latch_blocks:
            decision = None
            gate_state, gate_reason = "HOLD", "reset_mode_reentry_required"
        elif mode_blocks_commands:
            decision = None
            gate_state, gate_reason = mode_gate.state, mode_gate.reason
        elif ocs_rearm_blocks:
            decision = None
            if initial_violation is None:
                gate_state, gate_reason = "HOLD", "ocs_initial_command_wait"
            else:
                gate_state = "HOLD"
                gate_reason = f"ocs_initial_command_unsynchronized:{initial_violation.joint_name}"
        elif self.latest_command is None or self.latest_measured is None:
            decision = None
            gate_state, gate_reason = "HOLD", "joint_step_data_unavailable"
        else:
            was_latched = self.joint_step_guard.latched
            decision = apply_joint_step_safety(
                gate.state, gate.reason, self.joint_step_guard,
                self.latest_command, self.latest_measured, MODEL_JOINT_NAMES)
            gate_state, gate_reason = decision.state, decision.reason
            if decision.violation is not None and not was_latched:
                violation = decision.violation
                self.handle_joint_step_violation(violation, now)
                gate_state = "HOLD"
                gate_reason = self.safety_arbiter.reason
        current_gate = (gate_state, gate_reason)
        if current_gate != self.last_gate:
            self.get_logger().warning(
                f"command gate={gate_state}: {gate_reason}")
            self.last_gate = current_gate
        status = String()
        status.data = f"{gate_state}:{gate_reason}"
        self.gate_pub.publish(status)

        # Observation-only commissioning mode: publishers exist for graph
        # inspection, but no message is sent to any official motion topic.
        if self.dry_run:
            if decision is not None and decision.state == "ACTIVE":
                self.joint_step_guard.commit(self.latest_command)
            return

        if command_route == "RESET":
            if self.reset_command is None:
                self.reset_command = reset_command_seed(self.latest_measured)
                if self.reset_command is None:
                    self.publish_zero_base()
                    return
                self.last_reset_command_at = now
            dt = max(1.0e-4, now - self.last_reset_command_at)
            self.reset_command = ramp_positions(
                self.reset_command, RESET_JOINT_POSITIONS,
                self.reset_max_speed_rad_s, dt)
            self.last_reset_command_at = now
            groups = split_model_command(self.reset_command)
            self.torso_pub.publish(self.joint_message(*groups["torso"]))
            self.left_pub.publish(self.joint_message(*groups["left"]))
            self.right_pub.publish(self.joint_message(*groups["right"]))
            self.last_sent_upper = tuple(self.reset_command)
            self.publish_zero_base()
            return

        if reset_active:
            self.publish_zero_base()
            return

        # In mode2 (or any nonzero/unavailable VR mode), and while waiting for
        # post-reset mode re-entry, never forward upper-body OCS2 commands.
        # A zero base command is still required to cancel the last velocity.
        if command_route == "BLOCKED":
            self.publish_zero_base()
            return

        positions = None if decision is None else decision.upper_body_positions
        if positions is not None:
            groups = split_model_command(positions)
            self.torso_pub.publish(self.joint_message(*groups["torso"]))
            self.left_pub.publish(self.joint_message(*groups["left"]))
            self.right_pub.publish(self.joint_message(*groups["right"]))
            self.last_sent_upper = tuple(positions)
            if decision.state == "ACTIVE":
                self.joint_step_guard.commit(self.latest_command)

        if self.fixed_base:
            return
        if decision is None or decision.zero_base:
            self.publish_zero_base()
            return
        self.tick += 1
        if self.tick % 2:
            self.publish_base_motion_state(now)
            return
        previous_base_state = self.base_motion_filter.state
        vx, vy, wz = self.base_motion_filter.update(
            self.latest_base.linear.x, self.latest_base.linear.y,
            self.latest_base.angular.z, now)
        if self.base_motion_filter.state != previous_base_state:
            self.last_base_motion_state = None
        self.publish_base_motion_state(now)
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = vx
        msg.twist.linear.y = vy
        msg.twist.angular.z = wz
        self.base_pub.publish(msg)
        self.last_sent_base = [vx, vy, wz]

    def destroy_node(self):
        if not self.dry_run:
            for _ in range(5):
                self.publish_zero_base()
        super().destroy_node()


def main():
    run_node(RealCommandAdapter)


if __name__ == "__main__":
    main()
