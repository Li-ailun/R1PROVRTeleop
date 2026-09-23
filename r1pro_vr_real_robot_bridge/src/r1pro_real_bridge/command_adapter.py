"""Gate and translate unchanged OCS2 outputs to official R1 Pro commands."""

import copy
import math
import time
from dataclasses import asdict

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from hdas_msg.msg import FeedbackStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, String
from teleoperation_msg_ros2.msg import VrPose

from .core import (BaseMotionHysteresis, FreshnessPolicy, HardwareBlockageLatch,
                   JointStepGuard,
                   MODEL_JOINT_NAMES,
                   OcsRearmGate, RESET_JOINT_POSITIONS, ResetController,
                   apply_joint_step_safety, evaluate_gate,
                   evaluate_vr_mode,
                   from_topic_hardware_command, positions_in_name_order,
                   mode_transition_requires_rearm, ramp_positions,
                   select_command_route, split_model_command,
                   VrHeadMotionTracker)
from .safety_history import SafetyHistoryRecorder


FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class RealCommandAdapter(Node):
    def __init__(self):
        super().__init__("r1pro_real_command_adapter")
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
        self.declare_parameter("base_release_linear_mps", 0.04)
        self.declare_parameter("base_release_angular_rps", 0.08)
        self.declare_parameter("base_release_duration_sec", 0.10)
        self.declare_parameter("base_stop_linear_mps", 0.02)
        self.declare_parameter("base_stop_angular_rps", 0.04)
        self.declare_parameter("base_stop_duration_sec", 0.15)
        self.declare_parameter("safety_history_sec", 10.0)
        self.declare_parameter("safety_log_dir", "logs/safety")
        self.motion_enabled = bool(self.get_parameter("motion_enabled").value)
        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.policy = FreshnessPolicy(
            float(self.get_parameter("state_timeout").value),
            float(self.get_parameter("command_timeout").value))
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
        self.vr_head_tracker = VrHeadMotionTracker()
        self.latest_vr_head = None
        self.raw_feedback = {
            group: {"position": [], "velocity": [], "effort": []}
            for group in ("torso", "left", "right")}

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
        self.base_motion_state_pub = self.create_publisher(
            String, "/r1pro/real/base_motion_state", 1)
        self.fsm_command_pub = self.create_publisher(Int32, "/fsm_command", 10)
        self.create_subscription(JointState, "/isaac/joint_command", self.command_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self.base_cb, 10)
        self.create_subscription(JointState, "/r1pro/real/joint_states", self.measured_cb, 10)
        self.create_subscription(Bool, "/r1pro/real/state_ready", self.ready_cb, 10)
        self.create_subscription(Int32, "/fsm_state", self.fsm_cb, FSM_QOS)
        self.create_subscription(VrPose, "/vr_pose", self.vr_cb, 10)
        self.create_subscription(
            Bool, "/r1pro/real/vr_targets_ready", self.targets_ready_cb,
            FSM_QOS)
        for component in ("torso", "arm_left", "arm_right", "chassis"):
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
            descriptions = "|".join(event.descriptions) or "BLOCKAGE_PROTECTION"
            self.get_logger().fatal(
                "\033[91m[HARDWARE ERROR] PERMANENT HOLD LATCHED: "
                f"component={event.component} joint={event.joint} "
                f"error_code={event.error_code} description={descriptions}; "
                "OCS2 forced to FSM=2, chassis zeroed, measured upper-body hold "
                "selected. Restart the real bridge only after inspecting and "
                "clearing the physical/driver fault.\033[0m")
            dump_path = self.safety_history.dump(asdict(event))
            self.get_logger().fatal(
                f"\033[91m[HARDWARE ERROR] Pre-fault history saved: "
                f"{dump_path}\033[0m")
            self.publish_hardware_blockage_hold(time.monotonic(), force_fsm=True)
            stop = Bool()
            stop.data = True
            self.ocs2_emergency_stop_pub.publish(stop)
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
        self.safety_history.append({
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
            "base_raw": [self.latest_base.linear.x, self.latest_base.linear.y,
                         self.latest_base.angular.z],
            "base_sent": list(self.last_sent_base),
            "base_motion_state": self.base_motion_filter.state,
            "vr_head": self.latest_vr_head,
        })

    def command_cb(self, msg):
        try:
            ordered = positions_in_name_order(msg.name, msg.position, MODEL_JOINT_NAMES)
            self.latest_command = from_topic_hardware_command(ordered)
            self.command_stamps["joints"] = time.monotonic()
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=1.0)

    def base_cb(self, msg):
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
            for name in ("odom", "torso", "left", "right"):
                self.state_stamps[name] = now
        else:
            self.state_stamps.clear()

    def fsm_cb(self, msg):
        new_state = int(msg.data)
        self.ocs_rearm.observe_fsm(new_state, time.monotonic())
        reset = self.joint_step_guard.update_fsm(new_state, self.latest_measured)
        if reset and new_state == 3:
            self.get_logger().info(
                "Joint-step safety reinitialized from latest measured pose; "
                f"{self.joint_step_guard.max_step_deg:g}-degree latch cleared")
        self.fsm_state = new_state

    def vr_cb(self, msg):
        now = time.monotonic()
        new_mode = int(msg.control_mode)
        try:
            self.latest_vr_head = self.vr_head_tracker.update(
                msg.head_position, msg.head_quaternion, new_mode)
        except ValueError as error:
            self.get_logger().error(
                f"Invalid VR head pose for safety history: {error}",
                throttle_duration_sec=1.0)
        previous_mode = self.control_mode
        if mode_transition_requires_rearm(previous_mode, new_mode):
            self.ocs_rearm.begin(self.fsm_state, now)
            self.publish_fsm_command(2, now, force=True)
            self.get_logger().info(
                f"VR mode transition {previous_mode}->{new_mode}: OCS2 commanded "
                "to HOLD; a fresh session is required before robot commands reopen")
        mode_rearmed = self.reset_controller.update_mode(new_mode)
        self.control_mode = new_mode
        if mode_rearmed:
            self.get_logger().info(
                "Reset HOLD cleared by nonzero-to-mode0 transition; waiting for "
                "fresh target handshake and OCS2 session reinitialization")
        if self.reset_controller.update_request(bool(msg.need_reset_to_init), now):
            self.ocs_rearm.begin(self.fsm_state, now)
            self.reset_command = (None if self.latest_measured is None
                                  else tuple(self.latest_measured))
            self.last_reset_command_at = now
            self.publish_fsm_command(2, now, force=True)
            self.get_logger().warning(
                "\033[93m[RESET] need_reset_to_init rising edge: entering exclusive "
                "RESETTING; OCS2 switched to HOLD, commands blocked and base zero "
                f"selected; reset ramp={math.degrees(self.reset_max_speed_rad_s):g} "
                "deg/s\033[0m")

    def targets_ready_cb(self, msg):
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
        self.base_motion_filter.force_stop()
        self.publish_base_motion_state()
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        self.base_pub.publish(msg)
        self.last_sent_base = [0.0, 0.0, 0.0]

    def publish_hardware_blockage_hold(self, now, force_fsm=False):
        if force_fsm or self.fsm_state != 2:
            self.publish_fsm_command(2, now, force=force_fsm)
        status = String()
        status.data = "HOLD:hardware_error_latched"
        self.gate_pub.publish(status)
        self.last_gate = ("HOLD", "hardware_error_latched")
        if self.dry_run:
            return
        if self.latest_measured is not None:
            groups = split_model_command(self.latest_measured)
            self.torso_pub.publish(self.joint_message(*groups["torso"]))
            self.left_pub.publish(self.joint_message(*groups["left"]))
            self.right_pub.publish(self.joint_message(*groups["right"]))
            self.last_sent_upper = tuple(self.latest_measured)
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
        if self.hardware_blockage.latched:
            self.publish_hardware_blockage_hold(now)
            return
        gate = evaluate_gate(now, self.state_stamps, self.command_stamps,
                             self.fsm_state, self.motion_enabled, self.policy)
        previous_reset_state = self.reset_controller.state
        if self.latest_measured is not None:
            self.reset_controller.update_progress(self.latest_measured, now)
        # Do not open after a fixed delay: while commands are blocked OCS2 can
        # move its predicted state away from the measured robot pose.  Open on
        # the first command generated by the fresh FSM=3 session that is safe
        # relative to the latest measurement.  Unsafe startup frames remain
        # blocked without consuming the runtime joint-step latch.
        initial_command_fresh = (
            self.ocs_rearm.fsm3_since is not None
            and self.command_stamps.get("joints", -math.inf)
            > self.ocs_rearm.fsm3_since
            and self.command_stamps.get("base", -math.inf)
            > self.ocs_rearm.fsm3_since)
        initial_violation = None
        initial_command_safe = False
        if (self.ocs_rearm.blocks_commands and initial_command_fresh
                and self.latest_command is not None
                and self.latest_measured is not None
                and gate.state == "ACTIVE"):
            initial_violation = self.joint_step_guard.preview(
                self.latest_command, MODEL_JOINT_NAMES)
            initial_command_safe = initial_violation is None
        ocs_rearmed = self.ocs_rearm.update(
            now, initial_command_safe=initial_command_safe)
        if ocs_rearmed:
            if self.latest_measured is not None:
                self.joint_step_guard.reset(self.latest_measured)
            self.get_logger().info(
                "\033[92m[RESET] First fresh OCS2 command is within the joint-step "
                "limit; reference reinitialized and command gate may open\033[0m")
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
                    "blocked until mode leaves 0 and re-enters mode0\033[0m")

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
                self.get_logger().error(
                    "\033[91m[JOINT STEP SAFETY] LATCHED HOLD: "
                    f"joint={violation.joint_name} "
                    f"reference={violation.previous:+.6f} rad "
                    f"command={violation.current:+.6f} rad "
                    f"delta={violation.delta_deg:.3f} deg "
                    f"threshold={violation.threshold_deg:.3f} deg "
                    f"reason={decision.reason}; complete torso+left+right frame "
                    "rejected, measured-position HOLD selected, base zero selected. "
                    "Leave FSM=3 and re-enter FSM=3 to reinitialize.\033[0m")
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
                self.reset_command = tuple(self.latest_measured)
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
    rclpy.init()
    node = RealCommandAdapter()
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
