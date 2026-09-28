#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

grep -Fq 'python3 -m r1pro_real_bridge.gripper_adapter' "$ROOT/scripts/start_real_bridge.sh"
for variable in \
  R1PRO_GRIPPER_CLOSED_THRESHOLD \
  R1PRO_GRIPPER_OPEN_THRESHOLD \
  R1PRO_GRIPPER_CLOSED_TARGET \
  R1PRO_GRIPPER_OPEN_TARGET \
  R1PRO_GRIPPER_FEEDBACK_TIMEOUT_SEC \
  R1PRO_GRIPPER_COMMAND_RATE_HZ \
  R1PRO_GRIPPER_COMMAND_TIMEOUT_SEC; do
  grep -Fq "$variable" "$ROOT/config/real_robot.env"
  grep -Fq "$variable" "$ROOT/scripts/start_real_bridge.sh"
done

grep -Fq '/hdas/feedback_gripper_left' "$ROOT/scripts/start_real_bridge.sh"
grep -Fq '/hdas/feedback_gripper_right' "$ROOT/scripts/start_real_bridge.sh"
grep -Fq '/r1pro/real/gripper_state' "$ROOT/src/r1pro_real_bridge/monitor.py"
grep -Fq ': "${R1PRO_GRIPPER_OPEN_TARGET:=80.0}"' "$ROOT/config/real_robot.env"
grep -Fq '"open_target": 80.0' "$ROOT/src/r1pro_real_bridge/gripper_adapter.py"
grep -Fq 'left_gripper_close' "$ROOT/README.md"
grep -Fq 'right_gripper_close' "$ROOT/README.md"
echo "Gripper startup/config/monitor documentation wiring OK"
