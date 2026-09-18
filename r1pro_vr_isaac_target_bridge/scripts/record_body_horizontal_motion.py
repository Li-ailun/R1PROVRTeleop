#!/usr/bin/env python3

import argparse
import csv
import importlib.util
import math
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from teleoperation_msg_ros2.msg import VrPose


SCRIPT_DIR = Path(__file__).resolve().parent

# 直接复用当前仿真桥已经验证过的 position mapping
REFERENCE = SCRIPT_DIR / "vr_pose_to_isaac_targets.py"

spec = importlib.util.spec_from_file_location(
    "validated_vr_math", REFERENCE
)
vr_math = importlib.util.module_from_spec(spec)
spec.loader.exec_module(vr_math)


def mapped_delta(current, reference):
    raw = (
        float(current[0]) - float(reference[0]),
        float(current[1]) - float(reference[1]),
        float(current[2]) - float(reference[2]),
    )
    return tuple(float(v) for v in vr_math.map_vector(raw))


class Recorder(Node):
    def __init__(self, writer):
        super().__init__("vr_body_horizontal_recorder")

        self.writer = writer

        self.latest_head = None
        self.latest_mode = None

        self.prev_head = None
        self.session_anchor = None
        self.phase_anchor = None

        self.phase = "idle"
        self.trial = 0
        self.recording = False

        self.prev_ros_time = None

        self.create_subscription(
            VrPose,
            "/vr_pose",
            self.callback,
            10,
        )

    def callback(self, msg):
        head = tuple(float(x) for x in msg.head_position)

        ros_time = (
            float(msg.header.stamp.sec)
            + float(msg.header.stamp.nanosec) * 1e-9
        )

        self.latest_head = head
        self.latest_mode = int(msg.control_mode)

        if self.session_anchor is None:
            self.session_anchor = head

        if self.prev_head is None:
            self.prev_head = head
            self.prev_ros_time = ros_time
            return

        dt = ros_time - self.prev_ros_time

        if dt <= 0.0:
            self.prev_head = head
            self.prev_ros_time = ros_time
            return

        # --------------------------------------------------
        # 当前消息相对上一条消息的映射后增量
        # 以后门控真正关心的就是这些增量
        # --------------------------------------------------
        dx, dy, dz = mapped_delta(head, self.prev_head)

        # 整个session累计位移
        sx, sy, sz = mapped_delta(head, self.session_anchor)

        # 当前动作阶段累计位移
        if self.phase_anchor is not None:
            px, py, pz = mapped_delta(head, self.phase_anchor)
        else:
            px = py = pz = 0.0

        if self.recording:
            self.writer.writerow({
                "timestamp": ros_time,
                "trial": self.trial,
                "label": self.phase,
                "control_mode": self.latest_mode,

                "head_raw_x": head[0],
                "head_raw_y": head[1],
                "head_raw_z": head[2],

                "session_x": sx,
                "session_y": sy,
                "session_z": sz,

                "phase_x": px,
                "phase_y": py,
                "phase_z": pz,

                "dx": dx,
                "dy": dy,
                "dz": dz,

                "dt": dt,

                "vx": dx / dt,
                "vy": dy / dt,
                "vz": dz / dt,

                "abs_dx": abs(dx),
                "abs_dy": abs(dy),
            })

        self.prev_head = head
        self.prev_ros_time = ros_time

    def wait_for_vr(self):
        print("\n[INFO] 等待 /vr_pose ...")

        while rclpy.ok() and self.latest_head is None:
            rclpy.spin_once(self, timeout_sec=0.1)

        print("[PASS] /vr_pose 已收到")
        print(
            "[INFO] head_position = "
            f"({self.latest_head[0]:+.4f}, "
            f"{self.latest_head[1]:+.4f}, "
            f"{self.latest_head[2]:+.4f})"
        )
        print(f"[INFO] control_mode = {self.latest_mode}")

    def run_wait(self, duration):
        end = time.monotonic() + duration

        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def prepare_phase(self, trial, label):
        self.trial = trial
        self.phase = label
        self.phase_anchor = (
            tuple(self.latest_head)
            if self.latest_head is not None
            else None
        )


def countdown(node, text, sec):
    print()
    print("============================================================")
    print(f"下一动作：{text}")
    print("============================================================")

    for n in range(int(math.ceil(sec)), 0, -1):
        print(f"{n} ...", flush=True)
        node.run_wait(1.0)

    print("\a>>> 开始动作 <<<", flush=True)


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--repeats",
        type=int,
        default=5,
    )

    parser.add_argument(
        "--prepare-sec",
        type=float,
        default=3.0,
    )

    parser.add_argument(
        "--move-sec",
        type=float,
        default=3.0,
    )

    parser.add_argument(
        "--still-sec",
        type=float,
        default=3.0,
    )

    args = parser.parse_args()

    root = SCRIPT_DIR.parent

    out_dir = root / "logs" / "body_horizontal_motion"
    out_dir.mkdir(parents=True, exist_ok=True)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = out_dir / f"hmd_motion_{stamp}.csv"

    fields = [
        "timestamp",
        "trial",
        "label",
        "control_mode",

        "head_raw_x",
        "head_raw_y",
        "head_raw_z",

        "session_x",
        "session_y",
        "session_z",

        "phase_x",
        "phase_y",
        "phase_z",

        "dx",
        "dy",
        "dz",

        "dt",
        "vx",
        "vy",
        "vz",

        "abs_dx",
        "abs_dy",
    ]

    f = csv_path.open("w", newline="", buffering=1)
    writer = csv.DictWriter(f, fieldnames=fields)
    writer.writeheader()

    rclpy.init()
    node = Recorder(writer)

    sequence = [
        ("stationary", "保持自然静止", args.still_sec),

        ("forward", "明确向前移动", args.move_sec),
        ("backward", "明确向后移动", args.move_sec),

        ("stationary", "保持自然静止", args.still_sec),

        ("left", "明确向左移动", args.move_sec),
        ("right", "明确向右移动", args.move_sec),

        ("stationary", "保持自然静止", args.still_sec),
    ]

    try:
        node.wait_for_vr()

        print()
        print("============================================================")
        print("HMD 水平运动数据采集")
        print("============================================================")
        print(f"重复次数：{args.repeats}")
        print(f"输出文件：{csv_path}")
        print()
        print("注意：")
        print("1. 按自然动作移动，不要故意抑制头部左右晃动")
        print("2. 不需要启动 Isaac")
        print("3. 不需要启动 OCS2")
        print("4. 本脚本不会发布机器人控制命令")
        print("5. 被记录的是当前真实 /vr_pose 数据")
        print()

        input("戴好头盔、准备好后按 Enter 开始：")

        for trial in range(1, args.repeats + 1):

            print()
            print("############################################################")
            print(f"ROUND {trial}/{args.repeats}")
            print("############################################################")

            for label, text, duration in sequence:

                countdown(node, text, args.prepare_sec)

                node.prepare_phase(
                    trial,
                    label,
                )

                node.recording = True

                print(
                    f"[RECORD] {label} "
                    f"{duration:.1f} 秒"
                )

                node.run_wait(duration)

                node.recording = False

                if node.latest_head is not None:
                    px, py, pz = mapped_delta(
                        node.latest_head,
                        node.phase_anchor,
                    )

                    major = max(abs(px), abs(py))
                    minor = min(abs(px), abs(py))

                    if minor < 1e-9:
                        ratio = float("inf")
                    else:
                        ratio = major / minor

                    print(
                        "[DONE] "
                        f"phaseX={px * 1000:+.1f} mm  "
                        f"phaseY={py * 1000:+.1f} mm  "
                        f"major/minor={ratio:.2f}"
                    )

        print()
        print("============================================================")
        print("[PASS] 全部采集完成")
        print("============================================================")
        print(csv_path)

    except KeyboardInterrupt:
        print()
        print("[WARN] 用户中断")
        print("[PASS] 已采集的数据仍然保存在：")
        print(csv_path)

    finally:
        node.recording = False
        f.flush()
        f.close()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
