#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

for variable in \
  R1PRO_BASE_RELEASE_LINEAR_MPS \
  R1PRO_BASE_RELEASE_ANGULAR_RPS \
  R1PRO_BASE_RELEASE_DURATION_SEC \
  R1PRO_BASE_STOP_LINEAR_MPS \
  R1PRO_BASE_STOP_ANGULAR_RPS \
  R1PRO_BASE_STOP_DURATION_SEC; do
  grep -Fq "$variable" "$ROOT/config/real_robot.env"
  grep -Fq "$variable" "$ROOT/scripts/start_real_bridge.sh"
done
grep -Fq ': "${R1PRO_BASE_RELEASE_LINEAR_MPS:=0.070}"' \
  "$ROOT/config/real_robot.env"
grep -Fq ': "${R1PRO_BASE_STOP_LINEAR_MPS:=0.060}"' \
  "$ROOT/config/real_robot.env"
grep -Fq ': "${R1PRO_BASE_STOP_ANGULAR_RPS:=0.050}"' \
  "$ROOT/config/real_robot.env"
grep -Fq 'BaseMotionHysteresis' "$ROOT/src/r1pro_real_bridge/command_adapter.py"
grep -Fq '"/r1pro/real/base_motion_state"' \
  "$ROOT/src/r1pro_real_bridge/command_adapter.py"
grep -Fq '"/cmd_vel"' "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq '"/r1pro/real/base_motion_state"' "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq 'base-motion hysteresis' "$ROOT/README.md"
echo "Base-motion hysteresis startup/config/monitor wiring OK"
