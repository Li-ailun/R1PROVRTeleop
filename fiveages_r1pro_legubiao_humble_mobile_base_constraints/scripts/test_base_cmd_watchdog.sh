#!/usr/bin/env bash
set -Ee -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=189
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$ROOT/logs/watchdog_test"
mkdir -p "$ROS_LOG_DIR" "$ROOT/cache"
exec 9>"$ROOT/cache/watchdog_test.lock"
flock -n 9 || { echo "[FAIL] watchdog test already running" >&2; exit 1; }

WATCHDOG_PID=""
RAW_PID=""
cleanup() {
  [[ -n "$RAW_PID" ]] && kill "$RAW_PID" 2>/dev/null || true
  [[ -n "$WATCHDOG_PID" ]] && kill -INT "$WATCHDOG_PID" 2>/dev/null || true
  [[ -n "$RAW_PID" ]] && wait "$RAW_PID" 2>/dev/null || true
  [[ -n "$WATCHDOG_PID" ]] && wait "$WATCHDOG_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

python3 "$ROOT/scripts/base_cmd_vel_watchdog.py" \
  >"$ROS_LOG_DIR/watchdog.log" 2>&1 &
WATCHDOG_PID=$!
sleep 0.5

ros2 topic pub -r 20 /r1pro/ocs2_cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.4, y: 0.3}, angular: {z: 0.6}}' \
  >/dev/null 2>&1 &
RAW_PID=$!
sleep 0.5
CLAMPED="$(timeout 5s ros2 topic echo /cmd_vel --once)"
kill "$RAW_PID" 2>/dev/null || true
wait "$RAW_PID" 2>/dev/null || true
RAW_PID=""

read -r VX VY OMEGA < <(
  awk '
    /^linear:/ {section="linear"}
    /^angular:/ {section="angular"}
    section=="linear" && /x:/ {vx=$2}
    section=="linear" && /y:/ {vy=$2}
    section=="angular" && /z:/ {omega=$2}
    END {print vx, vy, omega}
  ' <<<"$CLAMPED"
)
python3 - "$VX" "$VY" "$OMEGA" <<'PY'
import math
import sys

vx, vy, omega = map(float, sys.argv[1:])
assert math.isclose(vx, 0.16, abs_tol=1e-6), (vx, vy, omega)
assert math.isclose(vy, 0.12, abs_tol=1e-6), (vx, vy, omega)
assert math.isclose(omega, 0.30, abs_tol=1e-6), (vx, vy, omega)
PY
echo "[PASS] watchdog clamps planar norm to 0.20 m/s and yaw to 0.30 rad/s"

sleep 0.35
STALE="$(timeout 5s ros2 topic echo /cmd_vel --once)"
if awk '/^[[:space:]]+[xyz]:/ {seen=1; v=$2+0; if (v > 1e-9 || v < -1e-9) bad=1} END {exit (!seen || bad)}' \
    <<<"$STALE"; then
  echo "[PASS] watchdog forces zero after the 0.20 s raw-command timeout"
else
  echo "[FAIL] watchdog output remained non-zero after timeout" >&2
  exit 1
fi
