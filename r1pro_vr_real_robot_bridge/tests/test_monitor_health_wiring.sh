#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

grep -Fq 'R1PRO_STALL_ERROR_DEG' "$ROOT/config/real_robot.env"
grep -Fq 'R1PRO_STALL_VELOCITY_RAD_S' "$ROOT/config/real_robot.env"
grep -Fq 'R1PRO_STALL_DURATION_SEC' "$ROOT/config/real_robot.env"
grep -Fq '/motion_target/target_joint_state_torso' \
  "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq '/hdas/feedback_status_' \
  "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq '/hdas/feedback_arm_temp_' \
  "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq '/r1pro/real/safety/state' \
  "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq '/r1pro/real/safety/reason' \
  "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq '/r1pro/real/safety/pause_request' \
  "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq '/r1pro/real/safety/stop_request' \
  "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq '[SAFETY]' "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq 'STALL_SUSPECTED' "$ROOT/README.md"
grep -Fq 'monitor-only' "$ROOT/README.md"

echo "Monitor health diagnostics wiring OK"
