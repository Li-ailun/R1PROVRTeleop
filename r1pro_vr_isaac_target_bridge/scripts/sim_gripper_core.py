#!/usr/bin/env python3
"""ROS-independent edge-triggered toggle logic for Isaac grippers."""

import math


class SimGripperToggleController:
    def __init__(self, *, closed_threshold_m, open_threshold_m,
                 closed_target_m, open_target_m, command_rate_hz,
                 command_timeout_sec):
        self.closed_threshold_m = float(closed_threshold_m)
        self.open_threshold_m = float(open_threshold_m)
        self.closed_target_m = float(closed_target_m)
        self.open_target_m = float(open_target_m)
        self.command_period_sec = 1.0 / float(command_rate_hz)
        self.command_timeout_sec = float(command_timeout_sec)
        if self.closed_threshold_m > self.open_threshold_m:
            raise ValueError("closed threshold must not exceed open threshold")
        if self.command_period_sec <= 0.0 or self.command_timeout_sec <= 0.0:
            raise ValueError("gripper timing parameters must be positive")

        self.last_button = None
        self.feedback_m = None
        self.stable_state = None
        self.pending_target_m = None
        self.command_started_at = None
        self.last_publish_at = None

    def observe_feedback(self, position_m):
        position_m = float(position_m)
        if not math.isfinite(position_m):
            return
        self.feedback_m = position_m
        if position_m <= self.closed_threshold_m:
            self.stable_state = "CLOSED"
        elif position_m > self.open_threshold_m:
            self.stable_state = "OPEN"

        if ((self.pending_target_m == self.open_target_m
             and position_m > self.open_threshold_m)
                or (self.pending_target_m == self.closed_target_m
                    and position_m <= self.closed_threshold_m)):
            self.pending_target_m = None
            self.command_started_at = None
            self.last_publish_at = None

    def cancel(self):
        self.pending_target_m = None
        self.command_started_at = None
        self.last_publish_at = None

    def update_button(self, pressed, *, mode, now):
        pressed = bool(pressed)
        rising = pressed and self.last_button is False
        self.last_button = pressed
        if int(mode) != 0:
            self.cancel()
            return None
        if not rising or self.stable_state is None:
            return None

        self.pending_target_m = (
            self.open_target_m
            if self.stable_state == "CLOSED"
            else self.closed_target_m
        )
        self.command_started_at = float(now)
        self.last_publish_at = None
        return self.pending_target_m

    def next_command(self, now):
        now = float(now)
        if self.pending_target_m is None:
            return None
        if now >= self.command_started_at + self.command_timeout_sec:
            self.cancel()
            return None
        if (self.last_publish_at is not None
                and now - self.last_publish_at < self.command_period_sec):
            return None
        self.last_publish_at = now
        return self.pending_target_m
