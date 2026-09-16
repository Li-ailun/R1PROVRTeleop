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

# The existing model Xacro flips this simulator coordinate. The real adapter
# cancels that internal compatibility flip at both ends; robot-space values
# remain in the URDF convention.
RIGHT_JOINT2_INDEX = 12


class JointGroup(NamedTuple):
    names: tuple[str, ...]
    positions: tuple[float, ...]


@dataclass(frozen=True)
class FreshnessPolicy:
    state_timeout: float = 0.25
    command_timeout: float = 0.15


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

    def check(self, candidate: Sequence[float], names: Sequence[str]):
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
            self.violation = JointStepViolation(
                str(names[index]), self.reference[index], values[index], deltas[index],
                math.degrees(deltas[index]), self.max_step_deg)
            self.latched = True
            return self.violation
        return None

    def commit(self, candidate: Sequence[float]):
        if self.latched:
            raise RuntimeError("cannot commit while joint-step guard is latched")
        self.reference = _finite_vector("joint-step command", candidate, 18)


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
    for name in ("odom", "torso", "left", "right"):
        stamp = state_stamps.get(name)
        if stamp is None or now - stamp < 0.0 or now - stamp > policy.state_timeout:
            return GateResult("HOLD", f"stale_state:{name}")
    if not motion_enabled:
        return GateResult("HOLD", "motion_disabled")
    if fsm_state != 3:
        return GateResult("READY", "fsm_not_3")
    for name in ("joints", "base"):
        stamp = command_stamps.get(name)
        if stamp is None or now - stamp < 0.0 or now - stamp > policy.command_timeout:
            return GateResult("HOLD", f"stale_command:{name}")
    return GateResult("ACTIVE", "ready")
