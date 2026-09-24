#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

WRAPPER="$ROOT/scripts/start_ocs2_mode0_recording.sh"
RECORDER="$ROOT/scripts/mode0_analysis_recorder.py"
VR_BRIDGE="$ROOT/scripts/vr_pose_to_isaac_targets.py"

grep -Fq 'mode0_analysis_recorder.py' "$WRAPPER"
grep -Fq 'RECORDER_PID' "$WRAPPER"
grep -Fq '"$ROOT/scripts/start_ocs2.sh"' "$WRAPPER"

grep -Fq '"/r1pro/sim/vr_control_mode"' "$VR_BRIDGE"
grep -Fq '"/r1pro/sim/vr_frame_json"' "$VR_BRIDGE"
grep -Fq '"/r1pro/sim/body_gate_state"' "$VR_BRIDGE"

grep -Fq '"/r1pro/sim/vr_control_mode"' "$RECORDER"
grep -Fq '"/r1pro/sim/vr_frame_json"' "$RECORDER"
grep -Fq '"/r1pro/sim/body_gate_state"' "$RECORDER"
grep -Fq '"/cmd_vel"' "$RECORDER"
grep -Fq 'control_mode != 0' "$RECORDER"

echo "Simulation mode-0 analysis recorder wiring OK"
