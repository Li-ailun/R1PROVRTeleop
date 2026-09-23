#!/usr/bin/env python3

import argparse
import csv
import math
import os
import queue
import threading
import time
from collections import deque
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


TORSO_NAMES = [
    "torso_joint1",
    "torso_joint2",
    "torso_joint3",
    "torso_joint4",
]


def nan():
    return float("nan")


def safe_float(v, default=float("nan")):
    try:
        return float(v)
    except Exception:
        return default


def stamp_to_sec(msg):
    try:
        return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
    except Exception:
        return nan()


def get_topic_type(node, topic, timeout_sec=10.0):
    deadline = time.monotonic() + timeout_sec

    while rclpy.ok() and time.monotonic() < deadline:
        for name, types in node.get_topic_names_and_types():
            if name == topic and types:
                return types[0]
        time.sleep(0.1)

    return None


def extract_head_y(msg):
    # Expected current VrPose format:
    # msg.head_position[1]
    if hasattr(msg, "head_position"):
        p = getattr(msg, "head_position")
        try:
            if len(p) >= 2:
                return float(p[1])
        except Exception:
            pass

    # Fallbacks for possible future message layouts.
    if hasattr(msg, "head"):
        head = getattr(msg, "head")
        if hasattr(head, "position"):
            pos = head.position
            if hasattr(pos, "y"):
                return float(pos.y)

    if hasattr(msg, "position"):
        pos = getattr(msg, "position")
        if hasattr(pos, "y"):
            return float(pos.y)

    return None


def extract_control_mode(msg):
    for field in ("control_mode", "mode"):
        if hasattr(msg, field):
            try:
                return int(getattr(msg, field))
            except Exception:
                return str(getattr(msg, field))
    return ""


def extract_joint_vector(msg, field):
    values = getattr(msg, field, None)
    if values is None:
        return [nan()] * 4

    try:
        values = list(values)
    except Exception:
        return [nan()] * 4

    names = getattr(msg, "name", None)

    if names:
        try:
            names = list(names)
            by_name = {
                str(name): safe_float(values[i])
                for i, name in enumerate(names)
                if i < len(values)
            }

            if all(name in by_name for name in TORSO_NAMES):
                return [by_name[name] for name in TORSO_NAMES]
        except Exception:
            pass

    # /hdas/feedback_torso normally contains four torso joints.
    if len(values) >= 4:
        return [safe_float(values[i]) for i in range(4)]

    return [nan()] * 4


def extract_command_positions(msg):
    # sensor_msgs/JointState style
    if hasattr(msg, "position"):
        v = extract_joint_vector(msg, "position")
        if not all(math.isnan(x) for x in v):
            return v

    # Float64MultiArray/custom "data" style:
    # current real bridge upper-body vector starts with torso4.
    if hasattr(msg, "data"):
        try:
            values = list(msg.data)
            if len(values) >= 4:
                return [safe_float(values[i]) for i in range(4)]
        except Exception:
            pass

    return [nan()] * 4


def linear_slope(samples, window_sec):
    if len(samples) < 2:
        return nan()

    t_now = samples[-1][0]
    pts = [(t, z) for t, z in samples if t_now - t <= window_sec]

    if len(pts) < 2:
        return nan()

    t0 = pts[0][0]
    xs = [t - t0 for t, _ in pts]
    ys = [z for _, z in pts]

    mx = sum(xs) / len(xs)
    my = sum(ys) / len(ys)

    den = sum((x - mx) ** 2 for x in xs)
    if den < 1e-12:
        return nan()

    num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    return num / den


class VerticalSafetyCollector(Node):
    def __init__(self, args):
        super().__init__("r1pro_vertical_safety_collector")

        self.args = args
        self.window_sec = args.window_ms / 1000.0

        self.data_lock = threading.Lock()
        self.label_lock = threading.Lock()

        self.label = "unlabeled"

        self.latest_fb = {
            "mono": nan(),
            "pos": [nan()] * 4,
            "vel": [nan()] * 4,
            "eff": [nan()] * 4,
        }

        self.latest_cmd = {
            "mono": nan(),
            "pos": [nan()] * 4,
            "rate_deg_s": [nan()] * 4,
        }

        self.prev_cmd = None
        self.prev_cmd_time = None

        self.vr_history = deque()
        self.prev_vr_z = None
        self.prev_vr_time = None

        self.rows = queue.Queue(maxsize=50000)
        self.stop_writer = threading.Event()
        self.dropped_rows = 0

        os.makedirs(args.output_dir, exist_ok=True)

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.output_path = os.path.join(
            args.output_dir,
            f"vertical_safety_{timestamp}.csv",
        )

        self.fields = [
            "wall_time",
            "ros_time_sec",
            "vr_msg_stamp_sec",
            "label",
            "control_mode",

            "head_raw_y_m",
            "mapped_body_z_m",
            "vr_dzdt_single_mps",
            "vr_vz_window_mps",

            "torso_feedback_age_s",
            "ocs_command_age_s",
        ]

        for i in range(1, 5):
            self.fields += [
                f"torso_joint{i}_measured_rad",
                f"torso_joint{i}_measured_velocity_rad_s",
                f"torso_joint{i}_measured_velocity_deg_s",
                f"torso_joint{i}_effort",
                f"torso_joint{i}_ocs_command_rad",
                f"torso_joint{i}_ocs_command_rate_deg_s",
            ]

        self.writer_thread = threading.Thread(
            target=self.writer_loop,
            daemon=True,
        )
        self.writer_thread.start()

        self.label_thread = threading.Thread(
            target=self.label_loop,
            daemon=True,
        )
        self.label_thread.start()

        self.get_logger().info(
            f"Waiting for VR topic {args.vr_topic}"
        )
        vr_type = get_topic_type(self, args.vr_topic, 10.0)

        if vr_type is None:
            raise RuntimeError(
                f"Cannot discover topic type for {args.vr_topic}"
            )

        self.get_logger().info(
            f"VR topic type: {vr_type}"
        )
        vr_msg_cls = get_message(vr_type)

        self.create_subscription(
            vr_msg_cls,
            args.vr_topic,
            self.vr_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f"Waiting for torso feedback {args.feedback_topic}"
        )
        fb_type = get_topic_type(self, args.feedback_topic, 10.0)

        if fb_type is None:
            raise RuntimeError(
                f"Cannot discover topic type for {args.feedback_topic}"
            )

        self.get_logger().info(
            f"Torso feedback type: {fb_type}"
        )
        fb_msg_cls = get_message(fb_type)

        self.create_subscription(
            fb_msg_cls,
            args.feedback_topic,
            self.feedback_callback,
            qos_profile_sensor_data,
        )

        # OCS command is useful but optional.
        cmd_type = get_topic_type(self, args.ocs_topic, 5.0)

        if cmd_type is None:
            self.get_logger().warning(
                f"OCS command topic {args.ocs_topic} not found. "
                "VR + torso feedback will still be recorded."
            )
        else:
            self.get_logger().info(
                f"OCS command type: {cmd_type}"
            )

            cmd_msg_cls = get_message(cmd_type)

            self.create_subscription(
                cmd_msg_cls,
                args.ocs_topic,
                self.command_callback,
                qos_profile_sensor_data,
            )

        self.get_logger().info(
            f"CSV: {self.output_path}"
        )
        self.get_logger().info(
            f"VR smoothing window: {args.window_ms:.1f} ms"
        )

        print(
            "\n"
            "================ VERTICAL SAFETY COLLECTOR ================\n"
            "0 + Enter : unlabeled\n"
            "1 + Enter : stationary\n"
            "2 + Enter : normal squat/stand cycle\n"
            "3 + Enter : fast squat/stand cycle\n"
            "q + Enter : stop collector\n"
            "\n"
            "Direction does NOT need to be labeled manually.\n"
            "Positive vertical speed = UP, negative = DOWN.\n"
            "===========================================================\n",
            flush=True,
        )

    def feedback_callback(self, msg):
        now = time.monotonic()

        pos = extract_joint_vector(msg, "position")
        vel = extract_joint_vector(msg, "velocity")
        eff = extract_joint_vector(msg, "effort")

        with self.data_lock:
            self.latest_fb = {
                "mono": now,
                "pos": pos,
                "vel": vel,
                "eff": eff,
            }

    def command_callback(self, msg):
        now = time.monotonic()
        pos = extract_command_positions(msg)

        rate = [nan()] * 4

        if (
            self.prev_cmd is not None
            and self.prev_cmd_time is not None
        ):
            dt = now - self.prev_cmd_time

            if 0.001 <= dt <= 0.2:
                for i in range(4):
                    a = self.prev_cmd[i]
                    b = pos[i]

                    if not math.isnan(a) and not math.isnan(b):
                        rate[i] = math.degrees((b - a) / dt)

        self.prev_cmd = list(pos)
        self.prev_cmd_time = now

        with self.data_lock:
            self.latest_cmd = {
                "mono": now,
                "pos": pos,
                "rate_deg_s": rate,
            }

    def vr_callback(self, msg):
        now = time.monotonic()
        z = extract_head_y(msg)

        if z is None:
            self.get_logger().warning(
                "VrPose message does not expose head_position[1]",
                throttle_duration_sec=2.0,
            )
            return

        # mapping currently used by this project:
        # mapped body Z = raw HMD Y
        mapped_z = z

        single_rate = nan()

        if (
            self.prev_vr_z is not None
            and self.prev_vr_time is not None
        ):
            dt = now - self.prev_vr_time

            if 0.001 <= dt <= 0.2:
                single_rate = (z - self.prev_vr_z) / dt

        self.prev_vr_z = z
        self.prev_vr_time = now

        self.vr_history.append((now, z))

        # Keep enough history for stable short-window calculation.
        while (
            self.vr_history
            and now - self.vr_history[0][0] > 0.5
        ):
            self.vr_history.popleft()

        smooth_rate = linear_slope(
            self.vr_history,
            self.window_sec,
        )

        with self.data_lock:
            fb = {
                "mono": self.latest_fb["mono"],
                "pos": list(self.latest_fb["pos"]),
                "vel": list(self.latest_fb["vel"]),
                "eff": list(self.latest_fb["eff"]),
            }

            cmd = {
                "mono": self.latest_cmd["mono"],
                "pos": list(self.latest_cmd["pos"]),
                "rate_deg_s": list(
                    self.latest_cmd["rate_deg_s"]
                ),
            }

        with self.label_lock:
            label = self.label

        fb_age = (
            now - fb["mono"]
            if not math.isnan(fb["mono"])
            else nan()
        )

        cmd_age = (
            now - cmd["mono"]
            if not math.isnan(cmd["mono"])
            else nan()
        )

        row = {
            "wall_time": datetime.now().isoformat(
                timespec="milliseconds"
            ),
            "ros_time_sec":
                self.get_clock().now().nanoseconds * 1e-9,
            "vr_msg_stamp_sec": stamp_to_sec(msg),
            "label": label,
            "control_mode": extract_control_mode(msg),

            "head_raw_y_m": z,
            "mapped_body_z_m": mapped_z,
            "vr_dzdt_single_mps": single_rate,
            "vr_vz_window_mps": smooth_rate,

            "torso_feedback_age_s": fb_age,
            "ocs_command_age_s": cmd_age,
        }

        for i in range(4):
            v_rad_s = fb["vel"][i]

            row[
                f"torso_joint{i+1}_measured_rad"
            ] = fb["pos"][i]

            row[
                f"torso_joint{i+1}_measured_velocity_rad_s"
            ] = v_rad_s

            row[
                f"torso_joint{i+1}_measured_velocity_deg_s"
            ] = (
                math.degrees(v_rad_s)
                if not math.isnan(v_rad_s)
                else nan()
            )

            row[
                f"torso_joint{i+1}_effort"
            ] = fb["eff"][i]

            row[
                f"torso_joint{i+1}_ocs_command_rad"
            ] = cmd["pos"][i]

            row[
                f"torso_joint{i+1}_ocs_command_rate_deg_s"
            ] = cmd["rate_deg_s"][i]

        try:
            self.rows.put_nowait(row)
        except queue.Full:
            self.dropped_rows += 1

    def label_loop(self):
        mapping = {
            "0": "unlabeled",
            "1": "stationary",
            "2": "normal",
            "3": "fast",
        }

        while rclpy.ok():
            try:
                value = input().strip().lower()
            except EOFError:
                return
            except Exception:
                continue

            if value == "q":
                print(
                    "[INFO] Collector stop requested.",
                    flush=True,
                )
                rclpy.shutdown()
                return

            if value not in mapping:
                print(
                    "[WARN] Use 0 / 1 / 2 / 3 / q",
                    flush=True,
                )
                continue

            with self.label_lock:
                self.label = mapping[value]

            print(
                f"[LABEL] {self.label}",
                flush=True,
            )

    def writer_loop(self):
        with open(
            self.output_path,
            "w",
            newline="",
            buffering=1024 * 1024,
        ) as f:
            writer = csv.DictWriter(
                f,
                fieldnames=self.fields,
            )
            writer.writeheader()

            n = 0

            while (
                not self.stop_writer.is_set()
                or not self.rows.empty()
            ):
                try:
                    row = self.rows.get(timeout=0.2)
                except queue.Empty:
                    continue

                writer.writerow(row)
                n += 1

                if n % 100 == 0:
                    f.flush()

            f.flush()

    def close_writer(self):
        self.stop_writer.set()

        if self.writer_thread.is_alive():
            self.writer_thread.join(timeout=3.0)


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--vr-topic",
        default="/vr_pose",
    )

    parser.add_argument(
        "--feedback-topic",
        default="/hdas/feedback_torso",
    )

    parser.add_argument(
        "--ocs-topic",
        default="/isaac/joint_command",
    )

    parser.add_argument(
        "--window-ms",
        type=float,
        default=80.0,
    )

    parser.add_argument(
        "--output-dir",
        default=os.path.expanduser(
            "~/PROJECT/R1PROVRTeleop/"
            "r1pro_vr_real_robot_bridge/logs/"
            "vertical_safety"
        ),
    )

    args = parser.parse_args()

    rclpy.init()

    node = None

    try:
        node = VerticalSafetyCollector(args)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            print(
                f"\n[INFO] CSV saved: {node.output_path}",
                flush=True,
            )
            print(
                f"[INFO] dropped_rows={node.dropped_rows}",
                flush=True,
            )

            node.close_writer()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
