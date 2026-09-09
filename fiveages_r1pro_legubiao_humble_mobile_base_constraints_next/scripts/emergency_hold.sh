#!/usr/bin/env bash
set -Ee -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/source_env.sh"

echo "[SAFETY] Requesting HOLD and zero base velocity"
ros2 topic pub --times 5 -r 20 /r1pro/sphere_enable std_msgs/msg/Bool "{data: false}" \
  >/dev/null || true
ros2 topic pub --times 10 -r 20 /fsm_command std_msgs/msg/Int32 "{data: 2}" >/dev/null || true
ros2 topic pub --times 10 -r 20 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
  >/dev/null || true
echo "[STOP] HOLD requested; zero Twist sent"
