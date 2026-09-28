"""ROS-independent edge-triggered gripper toggle state machine."""

import math


class GripperToggleController:
    def __init__(self, *, closed_threshold, open_threshold, closed_target,
                 open_target, feedback_timeout_sec, command_rate_hz,
                 command_timeout_sec):
        self.closed_threshold = float(closed_threshold)
        self.open_threshold = float(open_threshold)
        self.closed_target = float(closed_target)
        self.open_target = float(open_target)
        self.feedback_timeout_sec = float(feedback_timeout_sec)
        self.command_period_sec = 1.0 / float(command_rate_hz)
        self.command_timeout_sec = float(command_timeout_sec)
        if self.closed_threshold > self.open_threshold:
            raise ValueError("closed threshold must not exceed open threshold")
        if min(self.feedback_timeout_sec, self.command_period_sec,
               self.command_timeout_sec) <= 0.0:
            raise ValueError("gripper timing parameters must be positive")

        self.last_button = None
        self.last_feedback = None
        self.last_feedback_at = None
        self.stable_state = None
        self.hold_target = None
        self.pending_target = None
        self.command_started_at = None
        self.last_publish_at = None
        self.last_rejection = None

    def observe_feedback(self, position, now):
        position = float(position)
        now = float(now)
        if not math.isfinite(position):
            raise ValueError("gripper feedback must be finite")
        self.last_feedback = position
        self.last_feedback_at = now
        if position <= self.closed_threshold:
            self.stable_state = "CLOSED"
        elif position > self.open_threshold:
            self.stable_state = "OPEN"

        if self.hold_target is None and self.stable_state is not None:
            self.hold_target = self._target_for_stable_state()

        if ((self.pending_target == self.open_target
             and position > self.open_threshold)
                or (self.pending_target == self.closed_target
                    and position <= self.closed_threshold)):
            self.pending_target = None
            self.command_started_at = None
            self.last_publish_at = None

    def _target_for_stable_state(self):
        if self.stable_state == "CLOSED":
            return self.closed_target
        if self.stable_state == "OPEN":
            return self.open_target
        return None

    def cancel(self):
        self.pending_target = None
        self.command_started_at = None
        self.last_publish_at = None

    def update_button(self, pressed, mode, now):
        pressed = bool(pressed)
        mode = int(mode)
        now = float(now)
        rising = pressed and self.last_button is False
        self.last_button = pressed
        self.last_rejection = None

        if mode != 0:
            self.cancel()
            return None
        if not rising:
            return None
        if self.last_feedback_at is None:
            self.last_rejection = "feedback_unavailable"
            return None
        if now - self.last_feedback_at > self.feedback_timeout_sec:
            self.last_rejection = "feedback_stale"
            return None
        if self.stable_state is None:
            self.last_rejection = "feedback_state_unknown"
            return None

        self.pending_target = (self.open_target if self.stable_state == "CLOSED"
                               else self.closed_target)
        self.hold_target = self.pending_target
        self.command_started_at = now
        self.last_publish_at = None
        return self.pending_target

    def next_command(self, now):
        now = float(now)
        if self.hold_target is None:
            return None
        if (self.pending_target is not None
                and now >= self.command_started_at + self.command_timeout_sec):
            fallback_target = self._target_for_stable_state()
            self.cancel()
            if fallback_target is not None:
                self.hold_target = fallback_target
            self.last_rejection = "command_timeout"
        if (self.last_publish_at is not None
                and now - self.last_publish_at < self.command_period_sec):
            return None
        self.last_publish_at = now
        return self.hold_target
