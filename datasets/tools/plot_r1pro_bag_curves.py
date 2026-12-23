#!/usr/bin/env python3

import argparse
from pathlib import Path
from collections import defaultdict

import matplotlib.pyplot as plt

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


TOPICS = {
    "left_fb": "/hdas/feedback_arm_left",
    "right_fb": "/hdas/feedback_arm_right",
    "torso_fb": "/hdas/feedback_torso",
    "chassis_fb": "/hdas/feedback_chassis",

    "left_cmd": "/motion_target/target_joint_state_arm_left",
    "right_cmd": "/motion_target/target_joint_state_arm_right",
    "torso_cmd": "/motion_target/target_joint_state_torso",
    "chassis_cmd": "/motion_target/target_speed_chassis",
}


def make_reader(bag_path):
    reader = rosbag2_py.SequentialReader()

    storage_options = rosbag2_py.StorageOptions(
        uri=str(bag_path),
        storage_id="mcap",
    )

    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )

    reader.open(storage_options, converter_options)
    return reader


def get_joint_names(msg):
    if getattr(msg, "name", None):
        return list(msg.name)

    n = max(
        len(getattr(msg, "position", [])),
        len(getattr(msg, "velocity", [])),
        len(getattr(msg, "effort", [])),
    )

    return [f"joint_{i}" for i in range(n)]


def append_joint_state(storage, t, msg):
    names = get_joint_names(msg)

    position = list(getattr(msg, "position", []))
    velocity = list(getattr(msg, "velocity", []))
    effort = list(getattr(msg, "effort", []))

    storage["time"].append(t)

    if not storage["names"]:
        storage["names"] = names

    storage["position"].append(position)
    storage["velocity"].append(velocity)
    storage["effort"].append(effort)


def value_at(row, i):
    if i < len(row):
        return row[i]
    return float("nan")


def plot_joint_position_compare(
    feedback,
    command,
    title,
    output_path,
):
    if not feedback["time"] and not command["time"]:
        print(f"[SKIP] no data: {title}")
        return

    names = feedback["names"] or command["names"]
    n = max(
        len(feedback["names"]),
        len(command["names"]),
    )

    if n == 0:
        print(f"[SKIP] no joints: {title}")
        return

    fig, axes = plt.subplots(
        n,
        1,
        figsize=(13, max(3, 2.2 * n)),
        sharex=True,
    )

    if n == 1:
        axes = [axes]

    for i in range(n):
        ax = axes[i]

        name = (
            names[i]
            if i < len(names)
            else f"joint_{i}"
        )

        if feedback["time"]:
            y = [
                value_at(row, i)
                for row in feedback["position"]
            ]

            ax.plot(
                feedback["time"],
                y,
                label="feedback",
                linewidth=1.0,
            )

        if command["time"]:
            y = [
                value_at(row, i)
                for row in command["position"]
            ]

            ax.plot(
                command["time"],
                y,
                label="command",
                linewidth=1.0,
                linestyle="--",
            )

        ax.set_ylabel(name)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right")

    axes[-1].set_xlabel("Time [s]")
    fig.suptitle(title)
    fig.tight_layout()

    fig.savefig(output_path, dpi=160)
    plt.close(fig)

    print(f"[SAVE] {output_path}")


def plot_joint_field(
    data,
    field,
    title,
    ylabel,
    output_path,
):
    if not data["time"]:
        print(f"[SKIP] no data: {title}")
        return

    rows = data[field]
    names = data["names"]

    if not rows:
        return

    n = max((len(row) for row in rows), default=0)

    if n == 0:
        print(f"[SKIP] empty field: {title}")
        return

    fig, axes = plt.subplots(
        n,
        1,
        figsize=(13, max(3, 2.2 * n)),
        sharex=True,
    )

    if n == 1:
        axes = [axes]

    for i in range(n):
        name = (
            names[i]
            if i < len(names)
            else f"joint_{i}"
        )

        y = [
            value_at(row, i)
            for row in rows
        ]

        axes[i].plot(
            data["time"],
            y,
            linewidth=1.0,
        )

        axes[i].set_ylabel(name)
        axes[i].grid(True, alpha=0.3)

    axes[-1].set_xlabel("Time [s]")
    fig.suptitle(f"{title} ({ylabel})")
    fig.tight_layout()

    fig.savefig(output_path, dpi=160)
    plt.close(fig)

    print(f"[SAVE] {output_path}")


def plot_chassis_command(data, output_path):
    if not data["time"]:
        print("[SKIP] no chassis command")
        return

    fig, axes = plt.subplots(
        3,
        1,
        figsize=(13, 8),
        sharex=True,
    )

    labels = [
        ("vx", data["vx"]),
        ("vy", data["vy"]),
        ("wz", data["wz"]),
    ]

    for ax, (name, values) in zip(axes, labels):
        ax.plot(
            data["time"],
            values,
            linewidth=1.0,
        )

        ax.set_ylabel(name)
        ax.grid(True, alpha=0.3)

    axes[-1].set_xlabel("Time [s]")
    fig.suptitle("Chassis command")
    fig.tight_layout()

    fig.savefig(output_path, dpi=160)
    plt.close(fig)

    print(f"[SAVE] {output_path}")


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "bag",
        help="rosbag2 directory",
    )

    parser.add_argument(
        "--output",
        default=None,
        help="output directory",
    )

    args = parser.parse_args()

    bag_path = Path(args.bag).resolve()

    if args.output:
        output_dir = Path(args.output).resolve()
    else:
        output_dir = bag_path.parent / f"{bag_path.name}_plots"

    output_dir.mkdir(parents=True, exist_ok=True)

    reader = make_reader(bag_path)

    topic_types = {
        x.name: x.type
        for x in reader.get_all_topics_and_types()
    }

    wanted_topics = set(TOPICS.values())

    msg_types = {}

    for topic in wanted_topics:
        if topic in topic_types:
            msg_types[topic] = get_message(topic_types[topic])
        else:
            print(f"[WARN] topic not in bag: {topic}")

    joint_data = {}

    for key in [
        "left_fb",
        "right_fb",
        "torso_fb",
        "chassis_fb",
        "left_cmd",
        "right_cmd",
        "torso_cmd",
    ]:
        joint_data[key] = {
            "time": [],
            "names": [],
            "position": [],
            "velocity": [],
            "effort": [],
        }

    chassis_cmd = {
        "time": [],
        "vx": [],
        "vy": [],
        "wz": [],
    }

    first_timestamp = None
    counts = defaultdict(int)

    while reader.has_next():
        topic, raw, timestamp = reader.read_next()

        if topic not in wanted_topics:
            continue

        if topic not in msg_types:
            continue

        if first_timestamp is None:
            first_timestamp = timestamp

        t = (timestamp - first_timestamp) * 1e-9

        msg = deserialize_message(
            raw,
            msg_types[topic],
        )

        counts[topic] += 1

        if topic == TOPICS["left_fb"]:
            append_joint_state(
                joint_data["left_fb"],
                t,
                msg,
            )

        elif topic == TOPICS["right_fb"]:
            append_joint_state(
                joint_data["right_fb"],
                t,
                msg,
            )

        elif topic == TOPICS["torso_fb"]:
            append_joint_state(
                joint_data["torso_fb"],
                t,
                msg,
            )

        elif topic == TOPICS["chassis_fb"]:
            append_joint_state(
                joint_data["chassis_fb"],
                t,
                msg,
            )

        elif topic == TOPICS["left_cmd"]:
            append_joint_state(
                joint_data["left_cmd"],
                t,
                msg,
            )

        elif topic == TOPICS["right_cmd"]:
            append_joint_state(
                joint_data["right_cmd"],
                t,
                msg,
            )

        elif topic == TOPICS["torso_cmd"]:
            append_joint_state(
                joint_data["torso_cmd"],
                t,
                msg,
            )

        elif topic == TOPICS["chassis_cmd"]:
            chassis_cmd["time"].append(t)
            chassis_cmd["vx"].append(msg.twist.linear.x)
            chassis_cmd["vy"].append(msg.twist.linear.y)
            chassis_cmd["wz"].append(msg.twist.angular.z)

    print("\n========== MESSAGE COUNTS ==========")

    for topic in TOPICS.values():
        print(f"{topic}: {counts[topic]}")

    print("====================================\n")

    # 双臂：目标位置 vs 实际位置
    plot_joint_position_compare(
        joint_data["left_fb"],
        joint_data["left_cmd"],
        "Left arm: command vs feedback",
        output_dir / "left_arm_position.png",
    )

    plot_joint_position_compare(
        joint_data["right_fb"],
        joint_data["right_cmd"],
        "Right arm: command vs feedback",
        output_dir / "right_arm_position.png",
    )

    # 腰部：目标位置 vs 实际位置
    plot_joint_position_compare(
        joint_data["torso_fb"],
        joint_data["torso_cmd"],
        "Torso: command vs feedback",
        output_dir / "torso_position.png",
    )

    # 反馈速度，观察运动是否丝滑
    plot_joint_field(
        joint_data["left_fb"],
        "velocity",
        "Left arm feedback velocity",
        "rad/s",
        output_dir / "left_arm_velocity.png",
    )

    plot_joint_field(
        joint_data["right_fb"],
        "velocity",
        "Right arm feedback velocity",
        "rad/s",
        output_dir / "right_arm_velocity.png",
    )

    plot_joint_field(
        joint_data["torso_fb"],
        "velocity",
        "Torso feedback velocity",
        "rad/s",
        output_dir / "torso_velocity.png",
    )

    # 腰部 effort 也顺手画出来
    plot_joint_field(
        joint_data["torso_fb"],
        "effort",
        "Torso feedback effort",
        "effort",
        output_dir / "torso_effort.png",
    )

    # 底盘官方 feedback
    plot_joint_field(
        joint_data["chassis_fb"],
        "position",
        "Chassis feedback position",
        "position",
        output_dir / "chassis_feedback_position.png",
    )

    plot_joint_field(
        joint_data["chassis_fb"],
        "velocity",
        "Chassis feedback velocity",
        "velocity",
        output_dir / "chassis_feedback_velocity.png",
    )

    # 底盘 action
    plot_chassis_command(
        chassis_cmd,
        output_dir / "chassis_command.png",
    )

    print("\n[DONE]")
    print(f"Plots saved to:\n{output_dir}")


if __name__ == "__main__":
    main()
