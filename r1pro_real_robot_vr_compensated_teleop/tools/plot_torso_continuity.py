#!/usr/bin/env python3
import os
import argparse
from collections import defaultdict

import numpy as np
import matplotlib.pyplot as plt

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_bag_messages(bag_path, topic_type_map):
    storage_options = rosbag2_py.StorageOptions(
        uri=bag_path,
        storage_id='sqlite3'
    )
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr'
    )

    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topic_info = reader.get_all_topics_and_types()
    bag_topic_types = {t.name: t.type for t in topic_info}

    msg_types = {}
    for topic, typ in topic_type_map.items():
        if topic not in bag_topic_types:
            continue
        msg_types[topic] = get_message(typ)

    data = defaultdict(list)

    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        if topic not in msg_types:
            continue
        msg = deserialize_message(raw, msg_types[topic])
        t = t_ns * 1e-9
        data[topic].append((t, msg))

    return data


def jointstate_to_arrays(msg_list):
    ts = []
    vals = []
    for t, msg in msg_list:
        if not hasattr(msg, "position") or len(msg.position) < 4:
            continue
        ts.append(t)
        vals.append(list(msg.position[:4]))
    if len(ts) == 0:
        return np.array([]), np.zeros((0, 4))
    return np.array(ts), np.array(vals, dtype=float)


def vr_mode_transitions(vr_list):
    """
    返回：
      vr_ts: 时间数组
      vr_modes: mode数组
      transitions: [(t, prev_mode, cur_mode), ...]
    """
    vr_ts = []
    vr_modes = []
    transitions = []

    last_mode = None
    for t, msg in vr_list:
        mode = int(msg.control_mode)
        vr_ts.append(t)
        vr_modes.append(mode)
        if last_mode is not None and mode != last_mode:
            transitions.append((t, last_mode, mode))
        last_mode = mode

    return np.array(vr_ts), np.array(vr_modes), transitions


def plot_joint(out_png, time_zero,
               t_off, off,
               t_cor, cor,
               t_fb, fb,
               transitions,
               joint_idx):
    plt.figure(figsize=(14, 6))

    if len(t_off) > 0:
        plt.plot(t_off - time_zero, off[:, joint_idx], label='official target')
    if len(t_cor) > 0:
        plt.plot(t_cor - time_zero, cor[:, joint_idx], label='corrected target')
    if len(t_fb) > 0:
        plt.plot(t_fb - time_zero, fb[:, joint_idx], label='feedback')

    # 标模式切换
    added_20 = False
    added_02 = False
    for t, prev_m, cur_m in transitions:
        x = t - time_zero
        if prev_m == 2 and cur_m == 0:
            plt.axvline(
                x=x,
                linestyle='--',
                linewidth=1.5,
                label='mode 2->0 resume' if not added_20 else None
            )
            added_20 = True
        elif prev_m == 0 and cur_m == 2:
            plt.axvline(
                x=x,
                linestyle=':',
                linewidth=1.2,
                label='mode 0->2 hold' if not added_02 else None
            )
            added_02 = True

    plt.xlabel('time (s)')
    plt.ylabel(f'joint[{joint_idx}] position')
    plt.title(f'Torso continuity - joint[{joint_idx}]')
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_png, dpi=150)
    plt.close()


def plot_all_in_one(out_png, time_zero,
                    t_off, off,
                    t_cor, cor,
                    t_fb, fb,
                    transitions):
    fig, axes = plt.subplots(4, 1, figsize=(14, 16), sharex=True)

    for j in range(4):
        ax = axes[j]
        if len(t_off) > 0:
            ax.plot(t_off - time_zero, off[:, j], label='official target')
        if len(t_cor) > 0:
            ax.plot(t_cor - time_zero, cor[:, j], label='corrected target')
        if len(t_fb) > 0:
            ax.plot(t_fb - time_zero, fb[:, j], label='feedback')

        added_20 = False
        added_02 = False
        for t, prev_m, cur_m in transitions:
            x = t - time_zero
            if prev_m == 2 and cur_m == 0:
                ax.axvline(
                    x=x,
                    linestyle='--',
                    linewidth=1.5,
                    label='mode 2->0 resume' if not added_20 else None
                )
                added_20 = True
            elif prev_m == 0 and cur_m == 2:
                ax.axvline(
                    x=x,
                    linestyle=':',
                    linewidth=1.2,
                    label='mode 0->2 hold' if not added_02 else None
                )
                added_02 = True

        ax.set_ylabel(f'joint[{j}]')
        ax.grid(True)
        ax.legend(loc='best')

    axes[-1].set_xlabel('time (s)')
    fig.suptitle('Torso continuity: official vs corrected vs feedback', fontsize=14)
    plt.tight_layout(rect=[0, 0, 1, 0.98])
    plt.savefig(out_png, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', required=True, help='rosbag directory path')
    parser.add_argument('--outdir', required=True, help='output directory')
    args = parser.parse_args()

    os.makedirs(args.outdir, exist_ok=True)

    topic_type_map = {
        '/motion_target/target_joint_state_torso': 'sensor_msgs/msg/JointState',
        '/motion_target/target_joint_state_torso_official': 'sensor_msgs/msg/JointState',
        '/hdas/feedback_torso': 'sensor_msgs/msg/JointState',
        '/vr_pose': 'teleoperation_msg_ros2/msg/VrPose',
    }

    data = read_bag_messages(args.bag, topic_type_map)

    t_cor, cor = jointstate_to_arrays(data['/motion_target/target_joint_state_torso'])
    t_off, off = jointstate_to_arrays(data['/motion_target/target_joint_state_torso_official'])
    t_fb, fb = jointstate_to_arrays(data['/hdas/feedback_torso'])

    vr_ts, vr_modes, transitions = vr_mode_transitions(data['/vr_pose'])

    all_starts = []
    if len(t_cor) > 0:
        all_starts.append(t_cor[0])
    if len(t_off) > 0:
        all_starts.append(t_off[0])
    if len(t_fb) > 0:
        all_starts.append(t_fb[0])
    if len(vr_ts) > 0:
        all_starts.append(vr_ts[0])

    if len(all_starts) == 0:
        raise RuntimeError("No valid data found in bag.")

    time_zero = min(all_starts)

    # 单独4张
    for j in range(4):
        out_png = os.path.join(args.outdir, f'torso_joint_{j}.png')
        plot_joint(
            out_png, time_zero,
            t_off, off,
            t_cor, cor,
            t_fb, fb,
            transitions,
            j
        )

    # 总图1张
    out_png = os.path.join(args.outdir, 'torso_all_joints.png')
    plot_all_in_one(
        out_png, time_zero,
        t_off, off,
        t_cor, cor,
        t_fb, fb,
        transitions
    )

    # 输出 mode 切换清单
    txt_path = os.path.join(args.outdir, 'mode_transitions.txt')
    with open(txt_path, 'w') as f:
        f.write("Mode transitions (relative time in seconds):\n")
        for t, prev_m, cur_m in transitions:
            f.write(f"{t - time_zero:.6f}s : {prev_m} -> {cur_m}\n")

    print("Done.")
    print(f"Output dir: {args.outdir}")
    print("Generated files:")
    print("  torso_all_joints.png")
    for j in range(4):
        print(f"  torso_joint_{j}.png")
    print("  mode_transitions.txt")


if __name__ == '__main__':
    main()
