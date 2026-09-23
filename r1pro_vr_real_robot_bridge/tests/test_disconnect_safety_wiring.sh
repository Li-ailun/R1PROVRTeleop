#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMMAND="$ROOT/src/r1pro_real_bridge/command_adapter.py"
TARGET="$ROOT/src/r1pro_real_bridge/vr_target_bridge.py"

grep -Fq 'DisconnectButtonController' "$COMMAND"
grep -Fq '/r1pro/real/operator_pause' "$COMMAND"
grep -Fq '/r1pro/real/safety/pause_request' "$COMMAND"
grep -Fq '/r1pro/real/safety/stop_request' "$COMMAND"
grep -Fq '/r1pro/real/safety/state' "$COMMAND"
grep -Fq '/r1pro/real/safety/reason' "$COMMAND"
grep -Fq 'SafetyArbiter' "$COMMAND"
grep -Fq 'operator_pause' "$COMMAND"
grep -Fq 'operator_ocs_shutdown' "$COMMAND"
grep -Fq 'VrPoseFreezeGuard' "$COMMAND"
grep -Fq 'vr_pose_frozen:' "$COMMAND"
grep -Fq '[VR TRACKING FAILURE]' "$COMMAND"
grep -Fq '/r1pro/real/ocs2_emergency_stop' "$COMMAND"
grep -Fq '/r1pro/real/operator_pause' "$TARGET"
grep -Fq 'self.ready_delay.reset()' "$TARGET"
! grep -Fq 'self.latest_vr["left_disconnect"]' "$TARGET"
! grep -Fq 'self.latest_vr["right_disconnect"]' "$TARGET"

echo "[PASS] disconnect pause/resume and shutdown wiring"
