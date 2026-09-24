#!/usr/bin/env python3
"""Evaluate the production HMD horizontal gate from live /vr_pose data."""

import argparse
import csv
import importlib.util
import math
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node


SCRIPT_DIR = Path(__file__).resolve().parent
REFERENCE = SCRIPT_DIR / "vr_pose_to_isaac_targets.py"
SPEC = importlib.util.spec_from_file_location("production_vr_gate", REFERENCE)
vr_gate = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(vr_gate)


EXPECTED_STATE = {
    "forward": vr_gate.BodyHorizontalGate.FORWARD_BACK,
    "backward": vr_gate.BodyHorizontalGate.FORWARD_BACK,
    "left": vr_gate.BodyHorizontalGate.LEFT_RIGHT,
    "right": vr_gate.BodyHorizontalGate.LEFT_RIGHT,
}


def require_control_mode_zero(mode):
    if int(mode) != 0:
        raise RuntimeError(
            f"Gate accuracy phases require control_mode=0; received {mode}"
        )


class PhaseMetrics:
    def __init__(self, label):
        self.label = label
        self.total = 0
        self.correct_axis = 0
        self.wrong_axis = 0
        self.none = 0
        self.correct_sign = 0
        self.first_stamp = None
        self.activation_latency_sec = None

    def observe(self, elapsed, state, output_x, output_y):
        self.total += 1
        if self.first_stamp is None:
            self.first_stamp = float(elapsed)

        if self.label == "stationary":
            if state == vr_gate.BodyHorizontalGate.NONE:
                self.correct_axis += 1
                self.none += 1
            else:
                self.wrong_axis += 1
            return

        expected = EXPECTED_STATE[self.label]
        if state == vr_gate.BodyHorizontalGate.NONE:
            self.none += 1
            return
        if state != expected:
            self.wrong_axis += 1
            return

        self.correct_axis += 1
        if self.activation_latency_sec is None:
            self.activation_latency_sec = float(elapsed) - self.first_stamp

        if self.label == "forward" and output_x > 0.0:
            self.correct_sign += 1
        elif self.label == "backward" and output_x < 0.0:
            self.correct_sign += 1
        elif self.label == "left" and output_y > 0.0:
            self.correct_sign += 1
        elif self.label == "right" and output_y < 0.0:
            self.correct_sign += 1

    @property
    def recognition_rate(self):
        return self.correct_axis / self.total if self.total else 0.0

    @property
    def wrong_axis_rate(self):
        return self.wrong_axis / self.total if self.total else 0.0

    @property
    def sign_accuracy(self):
        return self.correct_sign / self.correct_axis if self.correct_axis else 0.0


class LiveGateEvaluator(Node):
    def __init__(self, writer, args):
        from teleoperation_msg_ros2.msg import VrPose

        super().__init__("vr_body_horizontal_gate_evaluator")
        self.writer = writer
        self.gate = vr_gate.BodyHorizontalGate(
            args.window_sec,
            args.activation_m,
            args.enter_ratio,
            args.hold_ratio,
            args.release_m,
            lateral_enter_ratio=args.lateral_enter_ratio,
        )
        self.latest_head = None
        self.latest_mode = None
        self.previous_head = None
        self.phase = "idle"
        self.trial = 0
        self.recording = False
        self.phase_start = None
        self.phase_metrics = None
        self.results = defaultdict(list)
        self.create_subscription(VrPose, "/vr_pose", self.callback, 10)

    def callback(self, msg):
        head = tuple(float(value) for value in msg.head_position)
        self.latest_head = head
        self.latest_mode = int(msg.control_mode)
        if self.previous_head is None:
            self.previous_head = head
            return

        raw_step = tuple(head[index] - self.previous_head[index] for index in range(3))
        self.previous_head = head
        if self.latest_mode != 0:
            self.gate.reset()
            return
        mapped = vr_gate.map_vector(raw_step)
        now = time.monotonic()
        output_x, output_y = self.gate.update(mapped[0], mapped[1], now)
        if not self.recording:
            return

        elapsed = now - self.phase_start
        self.phase_metrics.observe(
            elapsed, self.gate.state, output_x, output_y
        )
        primary, secondary = self._primary_secondary()
        ratio = abs(primary) / max(abs(secondary), 1.0e-9)
        self.writer.writerow({
            "wall_time": time.time(),
            "trial": self.trial,
            "label": self.phase,
            "control_mode": self.latest_mode,
            "raw_dx": raw_step[0],
            "raw_dy": raw_step[1],
            "raw_dz": raw_step[2],
            "mapped_dx": mapped[0],
            "mapped_dy": mapped[1],
            "mapped_dz": mapped[2],
            "forward_increment": self.gate.last_forward,
            "left_increment": self.gate.last_left,
            "window_forward": self.gate.window_forward,
            "window_left": self.gate.window_left,
            "intended_ratio": ratio,
            "gate_state": self.gate.state,
            "output_x": output_x,
            "output_y": output_y,
        })

    def _primary_secondary(self):
        if self.phase in ("forward", "backward"):
            return self.gate.window_forward, self.gate.window_left
        if self.phase in ("left", "right"):
            return self.gate.window_left, self.gate.window_forward
        forward = abs(self.gate.window_forward)
        left = abs(self.gate.window_left)
        return (forward, left) if forward >= left else (left, forward)

    def wait_for_vr(self):
        print("[INFO] Waiting for /vr_pose ...")
        while rclpy.ok() and self.latest_head is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        print(f"[PASS] /vr_pose received; control_mode={self.latest_mode}")

    def run_wait(self, duration):
        end = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def start_phase(self, trial, label):
        require_control_mode_zero(self.latest_mode)
        self.trial = trial
        self.phase = label
        self.gate.reset()
        self.previous_head = self.latest_head
        self.phase_metrics = PhaseMetrics(label)
        self.phase_start = time.monotonic()
        self.recording = True

    def finish_phase(self):
        self.recording = False
        result = self.phase_metrics
        self.results[self.phase].append(result)
        latency = (
            f"{result.activation_latency_sec * 1000.0:.0f} ms"
            if result.activation_latency_sec is not None else "--"
        )
        print(
            f"[RESULT] {self.phase:10s} recognition={result.recognition_rate:6.1%} "
            f"wrong_axis={result.wrong_axis_rate:6.1%} "
            f"sign={result.sign_accuracy:6.1%} latency={latency}"
        )

    def print_summary(self):
        print("\n================ GATE SUMMARY ================")
        for label in ("stationary", "forward", "backward", "left", "right"):
            values = self.results[label]
            total = sum(item.total for item in values)
            correct = sum(item.correct_axis for item in values)
            wrong = sum(item.wrong_axis for item in values)
            signs = sum(item.correct_sign for item in values)
            latencies = [
                item.activation_latency_sec for item in values
                if item.activation_latency_sec is not None
            ]
            recognition = correct / total if total else 0.0
            wrong_rate = wrong / total if total else 0.0
            sign_rate = signs / correct if correct else 0.0
            latency_ms = (
                1000.0 * sum(latencies) / len(latencies)
                if latencies else math.nan
            )
            print(
                f"{label:10s} recognition={recognition:6.1%} "
                f"wrong_axis={wrong_rate:6.1%} sign={sign_rate:6.1%} "
                f"mean_latency={latency_ms:.0f} ms"
            )


def countdown(node, text, seconds):
    print(f"\nNext: {text}")
    for value in range(int(math.ceil(seconds)), 0, -1):
        print(f"{value} ...", flush=True)
        node.run_wait(1.0)
    print("\a>>> START <<<", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--prepare-sec", type=float, default=3.0)
    parser.add_argument("--move-sec", type=float, default=3.0)
    parser.add_argument("--still-sec", type=float, default=3.0)
    parser.add_argument("--window-sec", type=float, default=0.30)
    parser.add_argument("--activation-m", type=float, default=0.005)
    parser.add_argument("--enter-ratio", type=float, default=1.8)
    parser.add_argument("--lateral-enter-ratio", type=float, default=0.8)
    parser.add_argument("--hold-ratio", type=float, default=0.8)
    parser.add_argument("--release-m", type=float, default=0.002)
    args = parser.parse_args()

    output_dir = SCRIPT_DIR.parent / "logs" / "body_horizontal_gate"
    output_dir.mkdir(parents=True, exist_ok=True)
    output_path = output_dir / (
        "gate_test_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv"
    )
    fields = [
        "wall_time", "trial", "label", "control_mode",
        "raw_dx", "raw_dy", "raw_dz",
        "mapped_dx", "mapped_dy", "mapped_dz",
        "forward_increment", "left_increment",
        "window_forward", "window_left", "intended_ratio",
        "gate_state", "output_x", "output_y",
    ]
    sequence = [
        ("stationary", "stand naturally still", args.still_sec),
        ("forward", "move clearly forward", args.move_sec),
        ("backward", "move clearly backward", args.move_sec),
        ("stationary", "stand naturally still", args.still_sec),
        ("left", "move clearly left", args.move_sec),
        ("right", "move clearly right", args.move_sec),
        ("stationary", "stand naturally still", args.still_sec),
    ]

    with output_path.open("w", newline="", buffering=1) as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        rclpy.init()
        node = LiveGateEvaluator(writer, args)
        try:
            node.wait_for_vr()
            print("[INFO] Read-only test: no Isaac, OCS2, or command publisher is used")
            print(f"[INFO] CSV: {output_path}")
            input("Wear the HMD and press Enter to begin: ")
            for trial in range(1, args.repeats + 1):
                print(f"\n############ ROUND {trial}/{args.repeats} ############")
                for label, text, duration in sequence:
                    countdown(node, text, args.prepare_sec)
                    node.start_phase(trial, label)
                    print(f"[RECORD] {label} for {duration:.1f} seconds")
                    node.run_wait(duration)
                    node.finish_phase()
            node.print_summary()
            print(f"[PASS] Saved: {output_path}")
        except KeyboardInterrupt:
            print(f"\n[WARN] Interrupted; partial CSV saved: {output_path}")
        finally:
            node.recording = False
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
