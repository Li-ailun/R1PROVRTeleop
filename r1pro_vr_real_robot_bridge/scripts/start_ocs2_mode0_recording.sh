#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/source_env.sh"

OUTPUT_DIR="${R1PRO_MODE0_ANALYSIS_DIR:-$ROOT/logs/mode0_analysis}"
mkdir -p "$OUTPUT_DIR"
SESSION_DIR="$OUTPUT_DIR/real_$(date +%Y%m%d_%H%M%S)"
ZERO_SETTLE_SEC="${R1PRO_MODE0_EVENT_ZERO_SETTLE_SEC:-0.5}"
RECORDER_PID=""

cleanup() {
  [[ -n "$RECORDER_PID" ]] && kill -TERM "$RECORDER_PID" 2>/dev/null || true
  [[ -n "$RECORDER_PID" ]] && wait "$RECORDER_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

python3 -m r1pro_real_bridge.mode0_analysis_recorder --ros-args \
  -p output_dir:="$SESSION_DIR" \
  -p zero_settle_sec:="$ZERO_SETTLE_SEC" &
RECORDER_PID=$!
echo "[INFO] Real mode-0 event recording ENABLED: $SESSION_DIR"
echo "[INFO] Event end condition: x_vel=0 continuously for ${ZERO_SETTLE_SEC}s"

"$ROOT/scripts/start_ocs2.sh"
