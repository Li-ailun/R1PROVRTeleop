"""ROS-independent mapping and safety logic."""

from dataclasses import dataclass
import math
from typing import Mapping, NamedTuple, Sequence


MODEL_TORSO_NAMES = tuple(f"torso_joint{i}" for i in range(1, 5))
MODEL_ARM_LEFT_NAMES = tuple(f"left_joint{i}" for i in range(1, 8))
MODEL_ARM_RIGHT_NAMES = tuple(f"right_joint{i}" for i in range(1, 8))
MODEL_JOINT_NAMES = MODEL_TORSO_NAMES + MODEL_ARM_LEFT_NAMES + MODEL_ARM_RIGHT_NAMES

ROBOT_TORSO_NAMES = tuple(f"torso_joint{i}" for i in range(1, 5))
ROBOT_ARM_LEFT_NAMES = tuple(f"left_arm_joint{i}" for i in range(1, 8))
ROBOT_ARM_RIGHT_NAMES = tuple(f"right_arm_joint{i}" for i in range(1, 8))

RESET_JOINT_POSITIONS = (
    0.47, -1.12, -1.24, 0.0,
    0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0,
    0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0,
)

# The existing model Xacro flips this simulator coordinate. The real adapter
# cancels that internal compatibility flip at both ends; robot-space values
# remain in the URDF convention.
RIGHT_JOINT2_INDEX = 12

# Keep the fixed-base hardware stream separate from the 21D/Isaac ports.
FIXED_JOINT_STATE = "/r1pro/real/fixed/joint_states"
FIXED_JOINT_COMMAND = "/r1pro/real/fixed/joint_command"
UPPER_STATUS_GROUPS = ("torso", "arm_left", "arm_right")


class JointGroup(NamedTuple):
    names: tuple[str, ...]
    positions: tuple[float, ...]


@dataclass(frozen=True)
class FreshnessPolicy:
    state_timeout: float = 0.25
    command_timeout: float = 0.15
    fixed_base: bool = False

    @property
    def state_names(self):
        return ("torso", "left", "right") if self.fixed_base else ("odom", "torso", "left", "right")

    @property
    def command_names(self):
        return ("joints",) if self.fixed_base else ("joints", "base")

    def commands_after(self, stamps, since):
        return since is not None and all(
            stamps.get(key, -math.inf) > since for key in self.command_names)


@dataclass(frozen=True)
class GateResult:
    state: str
    reason: str


@dataclass(frozen=True)
class JointStepViolation:
    joint_name: str
    previous: float
    current: float
    delta_rad: float
    delta_deg: float
    threshold_deg: float


@dataclass(frozen=True)
class JointStepDecision:
    state: str
    reason: str
    upper_body_positions: tuple[float, ...]
    zero_base: bool
    violation: JointStepViolation | None = None


@dataclass(frozen=True)
class HardwareBlockageEvent:
    component: str
    joint: str
    error_code: int
    descriptions: tuple[str, ...]
    detected_at: float


class HardwareBlockageLatch:
    """Permanent process-lifetime latch for any nonzero vendor error code."""

    BLOCKAGE_ERROR_BIT = 1 << 17

    def __init__(self):
        self.event = None

    @property
    def latched(self):
        return self.event is not None

    def observe(self, component, joint, error_code, descriptions, now):
        if self.event is not None:
            return self.event
        code = int(error_code)
        descriptions = tuple(str(value) for value in descriptions)
        if code == 0:
            return None
        self.event = HardwareBlockageEvent(
            str(component), str(joint), code, descriptions, float(now))
        return self.event


class VrHeadMotionTracker:
    """Track raw HMD pose and its relative motion from each mode-0 entry."""

    def __init__(self):
        self.anchor = None
        self.previous_mode = None

    @staticmethod
    def _normalized_quaternion(values):
        quaternion = tuple(float(value) for value in values)
        if len(quaternion) != 4:
            raise ValueError("head quaternion must contain four values")
        norm = math.sqrt(sum(value * value for value in quaternion))
        if norm < 1.0e-12:
            raise ValueError("head quaternion norm is zero")
        return tuple(value / norm for value in quaternion)

    @staticmethod
    def _relative_rpy(anchor, current):
        ax, ay, az, aw = anchor
        cx, cy, cz, cw = current
        # inverse(anchor) * current, both normalized xyzw quaternions
        x = aw * cx - ax * cw - ay * cz + az * cy
        y = aw * cy + ax * cz - ay * cw - az * cx
        z = aw * cz - ax * cy + ay * cx - az * cw
        w = aw * cw + ax * cx + ay * cy + az * cz
        roll = math.atan2(2.0 * (w * x + y * z),
                          1.0 - 2.0 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
        yaw = math.atan2(2.0 * (w * z + x * y),
                         1.0 - 2.0 * (y * y + z * z))
        return roll, pitch, yaw

    def update(self, position, quaternion, control_mode):
        position = tuple(float(value) for value in position)
        if len(position) != 3:
            raise ValueError("head position must contain three values")
        quaternion = self._normalized_quaternion(quaternion)
        mode = int(control_mode)
        if mode != 0:
            self.anchor = None
        elif self.previous_mode != 0 or self.anchor is None:
            self.anchor = (position, quaternion)
        self.previous_mode = mode
        if self.anchor is None:
            delta_position = None
            delta_rpy = None
        else:
            delta_position = tuple(value - origin
                                   for value, origin in zip(position, self.anchor[0]))
            delta_rpy = self._relative_rpy(self.anchor[1], quaternion)
        return {
            "position": position,
            "quaternion": quaternion,
            "control_mode": mode,
            "delta_position": delta_position,
            "delta_rpy_rad": delta_rpy,
        }


class JointStepGuard:
    """Latch when one upper-body command changes too far in one frame."""

    def __init__(self, max_step_deg: float):
        self.max_step_deg = float(max_step_deg)
        if not math.isfinite(self.max_step_deg) or self.max_step_deg <= 0.0:
            raise ValueError("max joint step must be a positive finite angle")
        self.max_step_rad = math.radians(self.max_step_deg)
        self.reference = None
        self.latched = False
        self.violation = None
        self.fsm_state = None
        self.recovery_armed = False

    def reset(self, reference: Sequence[float]):
        self.reference = _finite_vector("joint-step reference", reference, 18)
        self.latched = False
        self.violation = None

    def update_fsm(self, new_state: int, measured: Sequence[float] | None) -> bool:
        """Apply an FSM transition and report whether the reference was reset."""
        new_state = int(new_state)
        if new_state == self.fsm_state:
            return False

        reset_performed = False
        if self.latched:
            if self.fsm_state == 3 and new_state != 3:
                self.recovery_armed = True
            elif new_state == 3 and self.fsm_state != 3 and self.recovery_armed:
                if measured is not None:
                    self.reset(measured)
                    self.recovery_armed = False
                    reset_performed = True
        elif new_state == 3 and measured is not None:
            self.reset(measured)
            self.recovery_armed = False
            reset_performed = True

        self.fsm_state = new_state
        return reset_performed

    def preview(self, candidate: Sequence[float], names: Sequence[str]):
        """Report an excessive step without changing the latch state."""
        values = _finite_vector("joint-step candidate", candidate, 18)
        if len(names) != 18:
            raise ValueError(f"joint-step names must contain 18 names, got {len(names)}")
        if self.reference is None:
            raise RuntimeError("joint-step guard has no measured reference")
        if self.latched:
            return self.violation

        deltas = tuple(abs(current - previous)
                       for current, previous in zip(values, self.reference))
        index = max(range(18), key=deltas.__getitem__)
        if deltas[index] > self.max_step_rad:
            return JointStepViolation(
                str(names[index]), self.reference[index], values[index], deltas[index],
                math.degrees(deltas[index]), self.max_step_deg)
        return None

    def check(self, candidate: Sequence[float], names: Sequence[str]):
        violation = self.preview(candidate, names)
        if violation is not None and not self.latched:
            self.violation = violation
            self.latched = True
        return self.violation if self.latched else None

    def commit(self, candidate: Sequence[float]):
        if self.latched:
            raise RuntimeError("cannot commit while joint-step guard is latched")
        self.reference = _finite_vector("joint-step command", candidate, 18)


class ResetController:
    """Detect reset request edges and track feedback-based completion."""

    def __init__(self, tolerance_deg: float, stable_duration_sec: float,
                 timeout_sec: float):
        self.tolerance_deg = float(tolerance_deg)
        self.tolerance_rad = math.radians(self.tolerance_deg)
        self.stable_duration_sec = float(stable_duration_sec)
        self.timeout_sec = float(timeout_sec)
        if self.tolerance_rad <= 0.0:
            raise ValueError("reset tolerance must be positive")
        if self.stable_duration_sec <= 0.0 or self.timeout_sec <= 0.0:
            raise ValueError("reset durations must be positive")
        self.request_high = False
        self.state = "IDLE"
        self.started_at = None
        self.stable_since = None
        self.control_mode = None
        self.blocks_ocs = False

    def update_request(self, requested: bool, now: float) -> bool:
        requested = bool(requested)
        rising = requested and not self.request_high
        self.request_high = requested
        if rising:
            self.state = "RESETTING"
            self.started_at = float(now)
            self.stable_since = None
            self.blocks_ocs = True
        return rising

    def update_mode(self, control_mode: int) -> bool:
        """Clear the post-reset latch only on a nonzero-to-zero transition."""
        new_mode = int(control_mode)
        previous = self.control_mode
        self.control_mode = new_mode
        if (self.blocks_ocs and self.state != "RESETTING" and previous is not None
                and previous != 0 and new_mode == 0):
            self.blocks_ocs = False
            self.state = "IDLE"
            return True
        return False

    def update_progress(self, measured: Sequence[float], now: float) -> str:
        if self.state != "RESETTING":
            return self.state
        values = _finite_vector("reset measured state", measured, 18)
        if self.update_time(now) == "TIMEOUT":
            return self.state
        now = float(now)
        within = all(abs(current - target) <= self.tolerance_rad
                     for current, target in zip(values, RESET_JOINT_POSITIONS))
        if not within:
            self.stable_since = None
            return self.state
        if self.stable_since is None:
            self.stable_since = now
        if now - self.stable_since >= self.stable_duration_sec:
            self.state = "COMPLETE"
        return self.state

    def update_time(self, now: float) -> str:
        """Advance the reset timeout even when joint feedback is unavailable."""
        if self.state != "RESETTING":
            return self.state
        now = float(now)
        if now - self.started_at >= self.timeout_sec:
            self.state = "TIMEOUT"
            self.stable_since = None
        return self.state


def reset_command_seed(measured):
    """Return a validated reset ramp seed, or wait when feedback is absent."""
    if measured is None:
        return None
    return _finite_vector("reset measured state", measured, 18)


def runtime_stale_requires_stop(has_run: bool, safety_state: str,
                                gate_reason: str) -> bool:
    """Classify freshness loss as fatal only after commissioning completed."""
    stale = str(gate_reason).startswith(("stale_state:", "stale_command:"))
    intentional_hold = str(safety_state) in ("PAUSED", "RESETTING")
    return bool(has_run) and stale and not intentional_hold


def unsupported_mode_requires_stop(has_run: bool, control_mode: int) -> bool:
    """Unknown modes are fatal at runtime but only block during startup."""
    return bool(has_run) and int(control_mode) not in (0, 2)


class TargetReadyDelay:
    """Require a fresh mode-0 anchor to settle before opening commands."""

    def __init__(self, delay_sec: float):
        self.delay_sec = float(delay_sec)
        if not math.isfinite(self.delay_sec) or self.delay_sec < 0.0:
            raise ValueError("target ready delay must be finite and nonnegative")
        self.mode = None
        self.mode0_since = None

    def reset(self):
        """Forget the prior mode-0 session and require a new settle period."""
        self.mode = None
        self.mode0_since = None

    def update(self, mode: int, now: float) -> tuple[bool, bool]:
        mode = int(mode)
        now = float(now)
        entered_mode0 = mode == 0 and self.mode != 0
        if entered_mode0:
            self.mode0_since = now
        elif mode != 0:
            self.mode0_since = None
        self.mode = mode
        ready = (mode == 0 and self.mode0_since is not None
                 and now - self.mode0_since >= self.delay_sec)
        return entered_mode0, ready


class DisconnectButtonController:
    """Edge-triggered operator pause toggle and one-shot shutdown request.

    The right button has priority if both rising edges arrive in one VR frame.
    Return value is ``(paused, pause_toggled, shutdown_requested)``.
    """

    def __init__(self):
        self.paused = False
        self.previous_left = False
        self.previous_right = False

    def update(self, left_pressed: bool, right_pressed: bool, *, enabled=True):
        left_pressed = bool(left_pressed)
        right_pressed = bool(right_pressed)
        left_rising = left_pressed and not self.previous_left
        right_rising = right_pressed and not self.previous_right
        self.previous_left = left_pressed
        self.previous_right = right_pressed
        if not enabled:
            return self.paused, False, False
        if right_rising:
            return self.paused, False, True
        if left_rising:
            self.paused = not self.paused
            return self.paused, True, False
        return self.paused, False, False


@dataclass(frozen=True)
class VrPoseFreezeEvent:
    source: str
    pose: tuple[float, ...]


class VrPoseFreezeGuard:
    """Detect the vendor's simultaneous invalid-hand tracking sentinel."""

    SOURCES = ("head", "left_controller", "right_controller")
    INVALID_HAND_POSE = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)

    def __init__(self, consecutive_repeat_frames: int = 3):
        self.consecutive_repeat_frames = int(consecutive_repeat_frames)
        if self.consecutive_repeat_frames < 1:
            raise ValueError("VR freeze repeat count must be positive")
        self.repeat_count = 0

    def reset(self):
        self.repeat_count = 0

    def observe(self, head, left, right):
        current = tuple(tuple(float(value) for value in pose)
                        for pose in (head, left, right))
        if any(len(pose) != 7 for pose in current):
            raise ValueError("VR freeze guard expects three 7D poses")
        _, left, right = current
        if not (left == self.INVALID_HAND_POSE
                and right == self.INVALID_HAND_POSE):
            self.repeat_count = 0
            return None
        self.repeat_count += 1
        if self.repeat_count >= self.consecutive_repeat_frames:
            return VrPoseFreezeEvent(
                "left_controller+right_controller", left + right)
        return None


def vr_freeze_detection_enabled(control_mode, targets_ready: bool,
                                paused: bool, stopped: bool) -> bool:
    """Run freeze detection only in an established, active mode-0 session."""
    return (control_mode == 0 and bool(targets_ready)
            and not bool(paused) and not bool(stopped))


@dataclass(frozen=True)
class SafetyDecision:
    state: str
    reason: str
    changed: bool = False
    entered_stop: bool = False


class SafetyArbiter:
    """Single owner for recoverable pauses and restart-only stops."""

    STARTING = "STARTING"
    RUNNING = "RUNNING"
    PAUSED = "PAUSED"
    REARMING = "REARMING"
    RESETTING = "RESETTING"
    STOPPED = "STOPPED_LATCHED"

    RESUME_SOURCE = {
        "left_disconnect": "left_disconnect",
        "vr_mode_2": "vr_mode_0",
    }

    def __init__(self):
        self.state = self.STARTING
        self.reason = "startup"
        self.pause_source = None
        self.has_run = False

    @property
    def stopped(self):
        return self.state == self.STOPPED

    @property
    def paused(self):
        return self.state == self.PAUSED

    def _decision(self, old_state, *, entered_stop=False):
        return SafetyDecision(
            self.state, self.reason, self.state != old_state, entered_stop)

    def mark_running(self):
        old_state = self.state
        if not self.stopped:
            self.state = self.RUNNING
            self.reason = "ready"
            self.pause_source = None
            self.has_run = True
        return self._decision(old_state)

    def begin_rearm(self):
        old_state = self.state
        if not self.stopped:
            self.state = self.REARMING
            self.reason = "fresh_session_required"
            self.pause_source = None
        return self._decision(old_state)

    def begin_reset(self):
        old_state = self.state
        if not self.stopped:
            self.state = self.RESETTING
            self.reason = "reset"
            self.pause_source = None
        return self._decision(old_state)

    def request_pause(self, source):
        old_state = self.state
        source = str(source)
        if self.stopped:
            return self._decision(old_state)
        if source not in self.RESUME_SOURCE:
            raise ValueError(f"unsupported recoverable pause source: {source}")
        if self.state == self.RESETTING:
            return self._decision(old_state)
        if self.paused:
            return self._decision(old_state)
        self.state = self.PAUSED
        self.reason = source
        self.pause_source = source
        return self._decision(old_state)

    def request_resume(self, source):
        old_state = self.state
        source = str(source)
        if self.stopped or not self.paused:
            return self._decision(old_state)
        expected = self.RESUME_SOURCE[self.pause_source]
        if source != expected:
            return self._decision(old_state)
        return self.begin_rearm()

    def request_stop(self, reason):
        old_state = self.state
        if self.stopped:
            return self._decision(old_state)
        self.state = self.STOPPED
        self.reason = str(reason)
        self.pause_source = None
        return self._decision(old_state, entered_stop=True)


class BaseMotionHysteresis:
    """Suppress physically meaningless near-zero mobile-base commands."""

    def __init__(self, *, release_linear_mps, release_angular_rps,
                 release_duration_sec, stop_linear_mps, stop_angular_rps,
                 stop_duration_sec):
        self.release_linear_mps = float(release_linear_mps)
        self.release_angular_rps = float(release_angular_rps)
        self.release_duration_sec = float(release_duration_sec)
        self.stop_linear_mps = float(stop_linear_mps)
        self.stop_angular_rps = float(stop_angular_rps)
        self.stop_duration_sec = float(stop_duration_sec)
        values = (self.release_linear_mps, self.release_angular_rps,
                  self.release_duration_sec, self.stop_linear_mps,
                  self.stop_angular_rps, self.stop_duration_sec)
        if not all(math.isfinite(value) and value > 0.0 for value in values):
            raise ValueError("base-motion hysteresis parameters must be positive and finite")
        if (self.release_linear_mps <= self.stop_linear_mps
                or self.release_angular_rps <= self.stop_angular_rps):
            raise ValueError("base-motion release thresholds must exceed stop thresholds")
        self.state = "STOPPED"
        self.release_since = None
        self.stop_since = None

    def force_stop(self):
        self.state = "STOPPED"
        self.release_since = None
        self.stop_since = None

    def update(self, vx, vy, wz, now):
        command = (float(vx), float(vy), float(wz))
        now = float(now)
        if not all(math.isfinite(value) for value in command) or not math.isfinite(now):
            self.force_stop()
            return (0.0, 0.0, 0.0)
        linear = math.hypot(command[0], command[1])

        if self.state == "STOPPED":
            above_release = (linear > self.release_linear_mps
                             or abs(command[2]) > self.release_angular_rps)
            if not above_release:
                self.release_since = None
                return (0.0, 0.0, 0.0)
            if self.release_since is None:
                self.release_since = now
                return (0.0, 0.0, 0.0)
            if now < self.release_since + self.release_duration_sec:
                return (0.0, 0.0, 0.0)
            self.state = "MOVING"
            self.release_since = None
            self.stop_since = None
            return command

        below_stop = (linear < self.stop_linear_mps
                      and abs(command[2]) < self.stop_angular_rps)
        if not below_stop:
            self.stop_since = None
            return command
        if self.stop_since is None:
            self.stop_since = now
            return (0.0, 0.0, 0.0)
        if now < self.stop_since + self.stop_duration_sec:
            return (0.0, 0.0, 0.0)
        self.force_stop()
        return (0.0, 0.0, 0.0)


class OcsRearmGate:
    """Force HOLD and a fresh OCS2 session after a physical reset."""

    def __init__(self, settle_sec: float):
        self.settle_sec = float(settle_sec)
        if not math.isfinite(self.settle_sec) or self.settle_sec < 0.0:
            raise ValueError("OCS rearm settle time must be finite and nonnegative")
        self.blocks_commands = False
        self.hold_observed = False
        self.fsm3_since = None

    def begin(self, current_fsm: int | None = None, now: float | None = None):
        self.blocks_commands = True
        self.hold_observed = False
        self.fsm3_since = None
        if current_fsm is not None and int(current_fsm) == 2:
            self.observe_fsm(2, 0.0 if now is None else float(now))

    def desired_fsm(self, targets_ready: bool, reset_active: bool) -> int | None:
        if not self.blocks_commands:
            return None
        if reset_active or not self.hold_observed or not targets_ready:
            return 2
        return 3

    def observe_fsm(self, state: int, now: float):
        if not self.blocks_commands:
            return
        state = int(state)
        if state == 2:
            self.hold_observed = True
            self.fsm3_since = None
        elif state == 3 and self.hold_observed and self.fsm3_since is None:
            self.fsm3_since = float(now)

    def update(self, now: float, initial_command_safe: bool = False) -> bool:
        if (self.blocks_commands and self.fsm3_since is not None
                and bool(initial_command_safe)):
            self.blocks_commands = False
            return True
        return False


def ramp_positions(current: Sequence[float], target: Sequence[float],
                   max_speed_rad_s: float, dt: float) -> tuple[float, ...]:
    """Advance an 18-joint command toward a target without overshoot."""
    current_values = _finite_vector("reset ramp current", current, 18)
    target_values = _finite_vector("reset ramp target", target, 18)
    max_step = float(max_speed_rad_s) * float(dt)
    if not math.isfinite(max_step) or max_step <= 0.0:
        raise ValueError("reset ramp step must be positive and finite")
    result = []
    for value, goal in zip(current_values, target_values):
        delta = goal - value
        if abs(delta) <= max_step:
            result.append(goal)
        else:
            result.append(value + math.copysign(max_step, delta))
    return tuple(result)


def mode_transition_requires_rearm(previous_mode: int | None,
                                   new_mode: int) -> bool:
    """Every newly observed VR mode gets an isolated OCS2 session boundary."""
    return previous_mode is None or int(previous_mode) != int(new_mode)


def evaluate_vr_mode(control_mode: int | None,
                     targets_ready: bool) -> GateResult:
    """Only live mode 0 may forward OCS2 commands to the real robot."""
    if control_mode is None:
        return GateResult("HOLD", "vr_mode_unavailable")
    if int(control_mode) != 0:
        return GateResult("HOLD", f"vr_mode_{int(control_mode)}")
    if not targets_ready:
        return GateResult("HOLD", "vr_targets_not_ready")
    return GateResult("ACTIVE", "vr_mode_0")


def select_command_route(control_mode: int | None, targets_ready: bool,
                         reset_state: str,
                         reset_blocks_ocs: bool,
                         reset_can_publish: bool) -> str:
    """Choose the only command source allowed to reach official topics."""
    if reset_state == "RESETTING":
        return "RESET" if reset_can_publish else "BLOCKED"
    if (reset_blocks_ocs
            or evaluate_vr_mode(control_mode, targets_ready).state != "ACTIVE"):
        return "BLOCKED"
    return "OCS"


def apply_joint_step_safety(gate_state: str, gate_reason: str,
                            guard: JointStepGuard,
                            command: Sequence[float], measured: Sequence[float],
                            names: Sequence[str]) -> JointStepDecision:
    """Select the complete upper-body frame and base stop policy."""
    measured_values = _finite_vector("measured hold", measured, 18)
    command_values = _finite_vector("candidate command", command, 18)
    if guard.latched:
        return JointStepDecision(
            "HOLD", "joint_step_latched", measured_values, True, guard.violation)
    if gate_state != "ACTIVE":
        return JointStepDecision(
            gate_state, gate_reason, measured_values, True)
    if guard.reference is None:
        return JointStepDecision(
            "HOLD", "joint_step_uninitialized", measured_values, True)

    violation = guard.check(command_values, names)
    if violation is not None:
        return JointStepDecision(
            "HOLD", f"joint_step:{violation.joint_name}", measured_values, True,
            violation)
    return JointStepDecision("ACTIVE", gate_reason, command_values, False)


def _finite_vector(label: str, values: Sequence[float], length: int) -> tuple[float, ...]:
    if len(values) != length:
        raise ValueError(f"{label} must contain {length} positions, got {len(values)}")
    result = tuple(float(v) for v in values)
    if not all(math.isfinite(v) for v in result):
        raise ValueError(f"{label} contains a non-finite position")
    return result


def assemble_model_state(torso: Sequence[float], left: Sequence[float],
                         right: Sequence[float]) -> tuple[float, ...]:
    return (_finite_vector("torso", torso, 4) + _finite_vector("left arm", left, 7)
            + _finite_vector("right arm", right, 7))


def positions_in_name_order(names: Sequence[str], positions: Sequence[float],
                            expected_names: Sequence[str]) -> tuple[float, ...]:
    if len(names) != len(positions):
        raise ValueError("JointState name and position lengths differ")
    by_name = {str(name): float(value) for name, value in zip(names, positions)}
    missing = [name for name in expected_names if name not in by_name]
    if missing:
        raise ValueError(f"JointState is missing joints: {', '.join(missing)}")
    return _finite_vector("ordered JointState", [by_name[name] for name in expected_names],
                          len(expected_names))


def to_topic_hardware_state(model_positions: Sequence[float]) -> tuple[float, ...]:
    result = list(_finite_vector("model state", model_positions, 18))
    result[RIGHT_JOINT2_INDEX] *= -1.0
    return tuple(result)


def from_topic_hardware_command(topic_positions: Sequence[float]) -> tuple[float, ...]:
    result = list(_finite_vector("topic hardware command", topic_positions, 18))
    result[RIGHT_JOINT2_INDEX] *= -1.0
    return tuple(result)


def split_model_command(positions: Sequence[float]) -> dict[str, JointGroup]:
    values = _finite_vector("model command", positions, 18)
    return {
        "torso": JointGroup(ROBOT_TORSO_NAMES, values[0:4]),
        "left": JointGroup(ROBOT_ARM_LEFT_NAMES, values[4:11]),
        "right": JointGroup(ROBOT_ARM_RIGHT_NAMES, values[11:18]),
    }


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    values = (float(x), float(y), float(z), float(w))
    if not all(math.isfinite(v) for v in values):
        raise ValueError("quaternion contains a non-finite value")
    if sum(v * v for v in values) < 1.0e-12:
        raise ValueError("quaternion norm is zero")
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def apply_body_to_base_translation(x: float, y: float, yaw: float,
                                   body_to_base_x: float,
                                   body_to_base_y: float) -> tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * body_to_base_x - s * body_to_base_y,
            y + s * body_to_base_x + c * body_to_base_y)


def evaluate_gate(now: float, state_stamps: Mapping[str, float],
                  command_stamps: Mapping[str, float], fsm_state: int | None,
                  motion_enabled: bool, policy: FreshnessPolicy) -> GateResult:
    for name in policy.state_names:
        stamp = state_stamps.get(name)
        if stamp is None or now - stamp < 0.0 or now - stamp > policy.state_timeout:
            return GateResult("HOLD", f"stale_state:{name}")
    if not motion_enabled:
        return GateResult("HOLD", "motion_disabled")
    if fsm_state != 3:
        return GateResult("READY", "fsm_not_3")
    for name in policy.command_names:
        stamp = command_stamps.get(name)
        if stamp is None or now - stamp < 0.0 or now - stamp > policy.command_timeout:
            return GateResult("HOLD", f"stale_command:{name}")
    return GateResult("ACTIVE", "ready")
