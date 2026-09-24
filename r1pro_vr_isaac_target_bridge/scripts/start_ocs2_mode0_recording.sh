#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/bridge.env"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1090
source "$R1PRO_WBC_BASELINE/config/experiment.env"
# shellcheck disable=SC1090
source "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash"
# shellcheck disable=SC1090
source "$R1PRO_WBC_BASELINE/ros_ws/install/setup.bash"
set -u
export R1PRO_WBC_BASELINE ROS_DOMAIN_ID ROS_LOCALHOST_ONLY

OUTPUT_DIR="${R1PRO_MODE0_ANALYSIS_DIR:-$ROOT/logs/mode0_analysis}"
mkdir -p "$OUTPUT_DIR"
SESSION_DIR="$OUTPUT_DIR/sim_$(date +%Y%m%d_%H%M%S)"
ZERO_SETTLE_SEC="${R1PRO_MODE0_EVENT_ZERO_SETTLE_SEC:-0.5}"
RECORDER_PID=""

cleanup() {
  [[ -n "$RECORDER_PID" ]] && kill -TERM "$RECORDER_PID" 2>/dev/null || true
  [[ -n "$RECORDER_PID" ]] && wait "$RECORDER_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

python3 "$ROOT/scripts/mode0_analysis_recorder.py" \
  --output-dir "$SESSION_DIR" \
  --zero-settle-sec "$ZERO_SETTLE_SEC" &
RECORDER_PID=$!
echo "[INFO] Simulation mode-0 event recording ENABLED: $SESSION_DIR"
echo "[INFO] Event end condition: x_vel=0 continuously for ${ZERO_SETTLE_SEC}s"

"$ROOT/scripts/start_ocs2.sh"
