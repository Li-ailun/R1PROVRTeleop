#!/usr/bin/env python3
"""Create an interactive state/action-only report from an R1 Pro rosbag."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


GROUPS = {
    "torso": {
        "title": "Torso (4D)",
        "names": [f"torso_joint{i}" for i in range(1, 5)],
        "state_topic": "/hdas/feedback_torso",
        "action_topic": "/motion_target/target_joint_state_torso",
    },
    "left_arm": {
        "title": "Left arm (7D)",
        "names": [f"left_arm_joint{i}" for i in range(1, 8)],
        "state_topic": "/hdas/feedback_arm_left",
        "action_topic": "/motion_target/target_joint_state_arm_left",
    },
    "right_arm": {
        "title": "Right arm (7D)",
        "names": [f"right_arm_joint{i}" for i in range(1, 8)],
        "state_topic": "/hdas/feedback_arm_right",
        "action_topic": "/motion_target/target_joint_state_arm_right",
    },
    "chassis": {
        "title": "Chassis",
        "state_names": ["steer_front_left", "steer_front_right", "steer_rear"],
        "action_names": ["base_vx", "base_vy", "base_wz"],
        "state_topic": "/hdas/feedback_chassis",
        "action_topic": "/motion_target/target_speed_chassis",
    },
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate an interactive R1 Pro position-state/action rosbag report."
    )
    parser.add_argument("bag", type=Path, help="rosbag2 directory")
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output HTML path (default: <bag>/state_action_report.html)",
    )
    parser.add_argument(
        "--max-points",
        type=int,
        default=8000,
        help="Maximum displayed samples per curve; source bag is never modified",
    )
    parser.add_argument("--storage-id", default="mcap")
    parser.add_argument("--open-html", action="store_true")
    return parser.parse_args()


def extract_positions(message, expected_dim: int) -> list[float]:
    """Use array order, not the often group-level JointState.name field."""
    values = [float(value) for value in message.position]
    if len(values) != expected_dim:
        raise ValueError(
            f"expected {expected_dim} position values, received {len(values)}"
        )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("position array contains a non-finite value")
    return values


def decimate_series(times, values, max_points: int):
    if len(times) != len(values):
        raise ValueError("time/value length mismatch")
    if max_points < 2:
        raise ValueError("max_points must be at least 2")
    if len(times) <= max_points:
        return list(times), list(values)
    indices = sorted({
        round(index * (len(times) - 1) / (max_points - 1))
        for index in range(max_points)
    })
    return [times[index] for index in indices], [values[index] for index in indices]


def new_series(names):
    return [{"name": name, "t": [], "v": []} for name in names]


def append_values(series, timestamp_sec, values):
    for item, value in zip(series, values):
        item["t"].append(timestamp_sec)
        item["v"].append(float(value))


def empty_report_data():
    groups = {}
    for key, definition in GROUPS.items():
        state_names = definition.get("state_names", definition.get("names"))
        action_names = definition.get("action_names", definition.get("names"))
        groups[key] = {
            "title": definition["title"],
            "state": new_series(state_names),
            "action": new_series(action_names),
        }
    return groups


def read_bag(bag_path: Path, storage_id: str):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=storage_id),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    topic_types = {
        topic.name: topic.type for topic in reader.get_all_topics_and_types()
    }
    routes = {}
    for group, definition in GROUPS.items():
        routes[definition["state_topic"]] = (group, "state")
        routes[definition["action_topic"]] = (group, "action")
    message_types = {
        topic: get_message(topic_types[topic])
        for topic in routes
        if topic in topic_types
    }
    missing = sorted(set(routes) - set(message_types))
    for topic in missing:
        print(f"[WARN] topic not recorded: {topic}")

    groups = empty_report_data()
    counts = {topic: 0 for topic in routes}
    first_timestamp_ns = None
    last_timestamp_ns = None

    while reader.has_next():
        topic, raw, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        if first_timestamp_ns is None:
            first_timestamp_ns = timestamp_ns
        last_timestamp_ns = timestamp_ns
        time_sec = (timestamp_ns - first_timestamp_ns) * 1.0e-9
        message = deserialize_message(raw, message_types[topic])
        group, kind = routes[topic]
        expected_dim = len(groups[group][kind])
        try:
            if group == "chassis" and kind == "action":
                values = [
                    float(message.twist.linear.x),
                    float(message.twist.linear.y),
                    float(message.twist.angular.z),
                ]
            else:
                values = extract_positions(message, expected_dim)
        except (AttributeError, TypeError, ValueError) as error:
            print(f"[WARN] ignored malformed {topic} sample: {error}")
            continue
        append_values(groups[group][kind], time_sec, values)
        counts[topic] += 1

    if first_timestamp_ns is None:
        raise RuntimeError("none of the required state/action topics were found")
    duration_sec = (last_timestamp_ns - first_timestamp_ns) * 1.0e-9
    return groups, counts, duration_sec


def prepare_payload(bag_path, groups, counts, duration_sec, max_points):
    output_groups = {}
    for key, group in groups.items():
        output_groups[key] = {"title": group["title"], "state": [], "action": []}
        for kind in ("state", "action"):
            for series in group[kind]:
                times, values = decimate_series(
                    series["t"], series["v"], max_points=max_points
                )
                output_groups[key][kind].append({
                    "name": series["name"],
                    "t": [round(value, 6) for value in times],
                    "v": [round(value, 8) for value in values],
                    "source_samples": len(series["t"]),
                })
    return {
        "bag": str(bag_path),
        "duration_sec": round(duration_sec, 6),
        "max_points_per_curve": max_points,
        "topic_counts": counts,
        "groups": output_groups,
    }


def build_html(payload) -> str:
    payload_json = json.dumps(
        payload, ensure_ascii=False, separators=(",", ":")
    ).replace("</", "<\\/")
    template = r'''<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>R1 Pro rosbag state/action</title>
  <script src="https://cdn.plot.ly/plotly-2.35.2.min.js"></script>
  <style>
    body { margin: 0; font-family: system-ui, sans-serif; background: #f5f7fb; color: #182033; }
    header { padding: 16px 22px; background: #14213d; color: white; }
    header h1 { margin: 0 0 6px; font-size: 21px; }
    #summary { font-size: 13px; opacity: .88; overflow-wrap: anywhere; }
    .controls { display: flex; gap: 14px; align-items: center; flex-wrap: wrap; padding: 12px 22px; background: white; border-bottom: 1px solid #dce2ee; }
    select { padding: 6px 10px; border: 1px solid #aeb9cc; border-radius: 5px; background: white; }
    .hint { margin-left: auto; color: #566174; font-size: 12px; }
    .plot { width: 100%; height: 72vh; min-height: 520px; }
    #dual { display: grid; grid-template-rows: 1fr 1fr; }
    #dual .plot { height: 42vh; min-height: 340px; }
    .hidden { display: none !important; }
  </style>
</head>
<body>
  <header>
    <h1>R1 Pro rosbag State / Action</h1>
    <div id="summary"></div>
  </header>
  <div class="controls">
    <label>部位 <select id="groupSelect"></select></label>
    <label>模式
      <select id="modeSelect">
        <option value="dual">State + Action</option>
        <option value="overlay">Overlay</option>
        <option value="state">State only</option>
        <option value="action">Action only</option>
      </select>
    </label>
    <span class="hint">滚轮缩放，拖动平移，双击复位；点击图例可隐藏曲线</span>
  </div>
  <main>
    <section id="dual"><div id="statePlot" class="plot"></div><div id="actionPlot" class="plot"></div></section>
    <div id="overlayPlot" class="plot hidden"></div>
    <div id="singleStatePlot" class="plot hidden"></div>
    <div id="singleActionPlot" class="plot hidden"></div>
  </main>
<script>
const DATA = __PAYLOAD__;
const COLORS = ['#3366cc','#dc3912','#109618','#990099','#ff9900','#0099c6','#dd4477'];
const groupSelect = document.getElementById('groupSelect');
const modeSelect = document.getElementById('modeSelect');

for (const [key, value] of Object.entries(DATA.groups)) {
  const option = document.createElement('option'); option.value = key; option.textContent = value.title; groupSelect.appendChild(option);
}
document.getElementById('summary').textContent = `${DATA.bag} · duration ${DATA.duration_sec.toFixed(3)} s · display ≤ ${DATA.max_points_per_curve} points/curve`;

function traces(series, kind, overlay=false) {
  return series.map((item, index) => ({
    x: item.t, y: item.v, type: 'scattergl', mode: 'lines',
    name: `${kind}: ${item.name}`,
    line: {color: COLORS[index % COLORS.length], width: overlay ? 1.5 : 1.3, dash: kind === 'action' ? 'dash' : 'solid'},
    hovertemplate: `${item.name}<br>t=%{x:.4f}s<br>value=%{y:.7f}<extra>${kind}</extra>`
  }));
}
function layout(title) {
  return {
    title: {text: title, font: {size: 16}}, margin: {l: 70, r: 25, t: 50, b: 65},
    hovermode: 'x unified', legend: {orientation: 'h'},
    xaxis: {title: 'bag time [s]', rangeslider: {visible: true}, showgrid: true},
    yaxis: {title: 'position [rad] / base action [m/s, rad/s]', showgrid: true},
    paper_bgcolor: 'white', plot_bgcolor: '#fbfcff'
  };
}
const config = {responsive: true, displaylogo: false, scrollZoom: true};
function render() {
  const group = DATA.groups[groupSelect.value];
  const state = traces(group.state, 'state');
  const action = traces(group.action, 'action');
  Plotly.react('statePlot', state, layout(`${group.title} — State`), config);
  Plotly.react('actionPlot', action, layout(`${group.title} — Action`), config);
  Plotly.react('overlayPlot', [...traces(group.state,'state',true), ...traces(group.action,'action',true)], layout(`${group.title} — State / Action overlay`), config);
  Plotly.react('singleStatePlot', state, layout(`${group.title} — State`), config);
  Plotly.react('singleActionPlot', action, layout(`${group.title} — Action`), config);
  const ids = {dual:'dual', overlay:'overlayPlot', state:'singleStatePlot', action:'singleActionPlot'};
  for (const id of ['dual','overlayPlot','singleStatePlot','singleActionPlot']) document.getElementById(id).classList.add('hidden');
  document.getElementById(ids[modeSelect.value]).classList.remove('hidden');
}
groupSelect.addEventListener('change', render); modeSelect.addEventListener('change', render); render();
</script>
</body>
</html>'''
    return template.replace("__PAYLOAD__", payload_json)


def main():
    args = parse_args()
    bag_path = args.bag.expanduser().resolve()
    if not bag_path.is_dir():
        raise FileNotFoundError(f"rosbag directory not found: {bag_path}")
    if args.max_points < 2:
        raise ValueError("--max-points must be at least 2")
    output = (
        args.output.expanduser().resolve()
        if args.output is not None
        else bag_path / "state_action_report.html"
    )
    output.parent.mkdir(parents=True, exist_ok=True)

    groups, counts, duration_sec = read_bag(bag_path, args.storage_id)
    payload = prepare_payload(
        bag_path, groups, counts, duration_sec, args.max_points
    )
    output.write_text(build_html(payload), encoding="utf-8")

    print("\n========== R1 PRO STATE/ACTION REPORT ==========")
    print(f"bag:      {bag_path}")
    print(f"duration: {duration_sec:.3f} s")
    for topic, count in sorted(counts.items()):
        print(f"{count:8d}  {topic}")
    print(f"html:     {output}")
    print("================================================\n")
    if args.open_html:
        subprocess.Popen(
            ["xdg-open", str(output)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )


if __name__ == "__main__":
    main()
