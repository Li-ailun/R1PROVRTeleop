#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

WRAPPER="$ROOT/scripts/start_ocs2_mode0_recording.sh"

grep -Fq 'r1pro_real_bridge.mode0_analysis_recorder' "$WRAPPER"
grep -Fq 'RECORDER_PID' "$WRAPPER"
grep -Fq '"$ROOT/scripts/start_ocs2.sh"' "$WRAPPER"
grep -Fq '/cmd_vel' "$ROOT/src/r1pro_real_bridge/mode0_analysis_recorder.py"
grep -Fq '/motion_target/target_speed_chassis' "$ROOT/src/r1pro_real_bridge/mode0_analysis_recorder.py"
grep -Fq 'control_mode' "$ROOT/src/r1pro_real_bridge/mode0_analysis_recorder.py"

echo "Mode-0 analysis recorder explicit wrapper wiring OK"
