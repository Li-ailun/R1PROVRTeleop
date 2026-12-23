#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import annotations

import argparse
from pathlib import Path
from collections import defaultdict

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


WANTED_TOPICS = [
    "/hdas/feedback_arm_left",
    "/hdas/feedback_arm_right",
    "/hdas/feedback_torso",
    "/hdas/feedback_chassis",
    "/motion_target/target_joint_state_arm_left",
    "/motion_target/target_joint_state_arm_right",
    "/motion_target/target_joint_state_torso",
    "/motion_target/target_speed_chassis",
    "/vr_pose",
]


def parse_args():
    parser = argparse.ArgumentParser(
        description="Plot R1 Pro rosbag numeric topics (ignore images)."
    )
    parser.add_argument(
        "bag_path",
        type=Path,
        help="Path to rosbag directory, e.g. datasets/example_bag",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=None,
        help="Output plot directory. Default: <bag_path>/plots_numeric",
    )
    parser.add_argument(
        "--dpi",
        type=int,
        default=140,
        help="Figure DPI",
    )
    return parser.parse_args()


def new_series():
    return {"t": [], "v": []}


def add_point(store, key, t, v):
    if key not in store:
        store[key] = new_series()
    store[key]["t"].append(t)
    store[key]["v"].append(v)


def ensure_dir(p: Path):
    p.mkdir(parents=True, exist_ok=True)


def normalize_times(series_dict, t0):
    for _, s in series_dict.items():
        s["t"] = np.asarray(s["t"], dtype=float) - t0
        s["v"] = np.asarray(s["v"], dtype=float)


def normalize_nested(data, t0):
    for group in data.values():
        for field in group.values():
            normalize_times(field, t0)


def read_bag(bag_path: Path):
    storage_options = rosbag2_py.StorageOptions(
        uri=str(bag_path),
        storage_id="mcap",
    )
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )

    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topic_types = {
        topic.name: topic.type
        for topic in reader.get_all_topics_and_types()
    }

    # joint-like topics: topic -> {position|velocity|effort -> {joint_name -> series}}
    joint_topics = {
        topic: {
            "position": {},
            "velocity": {},
            "effort": {},
        }
        for topic in [
            "/hdas/feedback_arm_left",
            "/hdas/feedback_arm_right",
            "/hdas/feedback_torso",
            "/hdas/feedback_chassis",
            "/motion_target/target_joint_state_arm_left",
            "/motion_target/target_joint_state_arm_right",
            "/motion_target/target_joint_state_torso",
        ]
    }

    # chassis cmd
    chassis_cmd = {
        "linear_x": new_series(),
        "linear_y": new_series(),
        "angular_z": new_series(),
    }

    # vr pose
    vr_pose = {
        "head_x": new_series(),
        "head_y": new_series(),
        "head_z": new_series(),
    }

    t_min = None
    count_by_topic = defaultdict(int)

    while reader.has_next():
        topic_name, data, t_ns = reader.read_next()
        if topic_name not in WANTED_TOPICS:
            continue
        if topic_name not in topic_types:
            continue

        t = t_ns * 1e-9
        if t_min is None or t < t_min:
            t_min = t

        msg_type = get_message(topic_types[topic_name])
        msg = deserialize_message(data, msg_type)
        count_by_topic[topic_name] += 1

        if topic_name in joint_topics:
            names = list(msg.name) if hasattr(msg, "name") else []
            positions = list(msg.position) if hasattr(msg, "position") else []
            velocities = list(msg.velocity) if hasattr(msg, "velocity") else []
            efforts = list(msg.effort) if hasattr(msg, "effort") else []

            if not names:
                n = max(len(positions), len(velocities), len(efforts))
                names = [f"joint_{i}" for i in range(n)]

            for i, name in enumerate(names):
                if i < len(positions):
                    add_point(joint_topics[topic_name]["position"], name, t, positions[i])
                if i < len(velocities):
                    add_point(joint_topics[topic_name]["velocity"], name, t, velocities[i])
                if i < len(efforts):
                    add_point(joint_topics[topic_name]["effort"], name, t, efforts[i])

        elif topic_name == "/motion_target/target_speed_chassis":
            add_point(chassis_cmd, "linear_x", t, msg.twist.linear.x)
            add_point(chassis_cmd, "linear_y", t, msg.twist.linear.y)
            add_point(chassis_cmd, "angular_z", t, msg.twist.angular.z)

        elif topic_name == "/vr_pose":
            try:
                hp = list(msg.head_position)
                if len(hp) >= 3:
                    add_point(vr_pose, "head_x", t, hp[0])
                    add_point(vr_pose, "head_y", t, hp[1])
                    add_point(vr_pose, "head_z", t, hp[2])
            except Exception:
                pass

    if t_min is None:
        raise RuntimeError("No wanted topics were found in the bag.")

    normalize_nested(joint_topics, t_min)
    normalize_times(chassis_cmd, t_min)
    normalize_times(vr_pose, t_min)

    return joint_topics, chassis_cmd, vr_pose, dict(count_by_topic)


def plot_overlay_group(
    state_series: dict,
    cmd_series: dict,
    title: str,
    out_path: Path,
    ylabel: str = "value",
    dpi: int = 140,
):
    # feedback 与 command 的 JointState.name 可能不同。
    # 双臂/腰部按照 JointState 数组 index 对齐，而不是按照 name 字符串匹配。
    state_names = list(state_series.keys())
    cmd_names = list(cmd_series.keys())

    n = max(len(state_names), len(cmd_names))

    if n == 0:
        print(f"[SKIP] no data: {title}")
        return

    print(f"\\n[{title}]")
    print("  state names  :", state_names)
    print("  command names:", cmd_names)

    fig, axes = plt.subplots(
        nrows=n,
        ncols=1,
        figsize=(14, max(3, 2.2 * n)),
        sharex=True,
    )

    if n == 1:
        axes = [axes]

    for i, ax in enumerate(axes):
        state_name = state_names[i] if i < len(state_names) else None
        cmd_name = cmd_names[i] if i < len(cmd_names) else None

        # 实际状态：实线
        if state_name is not None:
            s = state_series[state_name]

            if len(s["t"]) > 0:
                ax.plot(
                    s["t"],
                    s["v"],
                    label="state",
                    linewidth=1.2,
                )

        # 指令：虚线
        if cmd_name is not None:
            c = cmd_series[cmd_name]

            if len(c["t"]) > 0:
                ax.plot(
                    c["t"],
                    c["v"],
                    label="command",
                    linewidth=1.0,
                    linestyle="--",
                    alpha=0.9,
                )

        # 图标题优先采用反馈话题的关节名称
        if state_name is not None:
            display_name = state_name
        elif cmd_name is not None:
            display_name = cmd_name
        else:
            display_name = f"joint_{i}"

        ax.set_title(f"{i}: {display_name}")
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right")

    axes[-1].set_xlabel("time [s]")
    fig.suptitle(title)
    fig.tight_layout()

    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)

    print(f"[SAVE] {out_path}")


def plot_single_group(
    series_dict: dict,
    title: str,
    out_path: Path,
    ylabel: str = "value",
    dpi: int = 140,
):
    names = sorted(series_dict.keys())
    if not names:
        return

    n = len(names)
    fig, axes = plt.subplots(
        nrows=n,
        ncols=1,
        figsize=(14, max(3, 2.2 * n)),
        sharex=True,
    )
    if n == 1:
        axes = [axes]

    for ax, name in zip(axes, names):
        s = series_dict[name]
        if len(s["t"]) > 0:
            ax.plot(s["t"], s["v"], linewidth=1.2)
        ax.set_ylabel(ylabel)
        ax.set_title(name)
        ax.grid(True, alpha=0.3)

    axes[-1].set_xlabel("time [s]")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)


def main():
    args = parse_args()

    bag_path = args.bag_path.resolve()
    if not bag_path.exists():
        raise FileNotFoundError(f"Bag path not found: {bag_path}")

    out_dir = args.out_dir
    if out_dir is None:
        out_dir = bag_path / "plots_numeric"
    out_dir = out_dir.resolve()
    ensure_dir(out_dir)

    joint_topics, chassis_cmd, vr_pose, counts = read_bag(bag_path)

    # Left arm
    plot_overlay_group(
        joint_topics["/hdas/feedback_arm_left"]["position"],
        joint_topics["/motion_target/target_joint_state_arm_left"]["position"],
        "Left Arm: state vs command (position)",
        out_dir / "left_arm_position.png",
        ylabel="rad",
        dpi=args.dpi,
    )
    plot_single_group(
        joint_topics["/hdas/feedback_arm_left"]["velocity"],
        "Left Arm: state velocity",
        out_dir / "left_arm_velocity.png",
        ylabel="rad/s",
        dpi=args.dpi,
    )
    plot_single_group(
        joint_topics["/hdas/feedback_arm_left"]["effort"],
        "Left Arm: state effort",
        out_dir / "left_arm_effort.png",
        ylabel="effort",
        dpi=args.dpi,
    )

    # Right arm
    plot_overlay_group(
        joint_topics["/hdas/feedback_arm_right"]["position"],
        joint_topics["/motion_target/target_joint_state_arm_right"]["position"],
        "Right Arm: state vs command (position)",
        out_dir / "right_arm_position.png",
        ylabel="rad",
        dpi=args.dpi,
    )
    plot_single_group(
        joint_topics["/hdas/feedback_arm_right"]["velocity"],
        "Right Arm: state velocity",
        out_dir / "right_arm_velocity.png",
        ylabel="rad/s",
        dpi=args.dpi,
    )
    plot_single_group(
        joint_topics["/hdas/feedback_arm_right"]["effort"],
        "Right Arm: state effort",
        out_dir / "right_arm_effort.png",
        ylabel="effort",
        dpi=args.dpi,
    )

    # Torso
    plot_overlay_group(
        joint_topics["/hdas/feedback_torso"]["position"],
        joint_topics["/motion_target/target_joint_state_torso"]["position"],
        "Torso: state vs command (position)",
        out_dir / "torso_position.png",
        ylabel="rad",
        dpi=args.dpi,
    )
    plot_single_group(
        joint_topics["/hdas/feedback_torso"]["velocity"],
        "Torso: state velocity",
        out_dir / "torso_velocity.png",
        ylabel="rad/s",
        dpi=args.dpi,
    )
    plot_single_group(
        joint_topics["/hdas/feedback_torso"]["effort"],
        "Torso: state effort",
        out_dir / "torso_effort.png",
        ylabel="effort",
        dpi=args.dpi,
    )

    # Chassis feedback
    plot_single_group(
        joint_topics["/hdas/feedback_chassis"]["position"],
        "Chassis feedback: position",
        out_dir / "chassis_feedback_position.png",
        ylabel="position",
        dpi=args.dpi,
    )
    plot_single_group(
        joint_topics["/hdas/feedback_chassis"]["velocity"],
        "Chassis feedback: velocity",
        out_dir / "chassis_feedback_velocity.png",
        ylabel="velocity",
        dpi=args.dpi,
    )
    plot_single_group(
        joint_topics["/hdas/feedback_chassis"]["effort"],
        "Chassis feedback: effort",
        out_dir / "chassis_feedback_effort.png",
        ylabel="effort",
        dpi=args.dpi,
    )

    # Chassis command
    plot_single_group(
        {
            "cmd_linear_x": chassis_cmd["linear_x"],
            "cmd_linear_y": chassis_cmd["linear_y"],
            "cmd_angular_z": chassis_cmd["angular_z"],
        },
        "Chassis command: target speed",
        out_dir / "chassis_command_speed.png",
        ylabel="m/s or rad/s",
        dpi=args.dpi,
    )

    # VR pose
    plot_single_group(
        vr_pose,
        "VR pose: head position",
        out_dir / "vr_head_position.png",
        ylabel="m",
        dpi=args.dpi,
    )

    print("\n================ Plot summary ================ ")
    print(f"Bag: {bag_path}")
    print(f"Output dir: {out_dir}")
    print("Recorded counts:")
    for topic, cnt in sorted(counts.items()):
        print(f"  {topic}: {cnt}")
    print("Generated figures:")
    for p in sorted(out_dir.glob("*.png")):
        print(f"  {p.name}")
    print("=============================================\n")


if __name__ == "__main__":
    main()
