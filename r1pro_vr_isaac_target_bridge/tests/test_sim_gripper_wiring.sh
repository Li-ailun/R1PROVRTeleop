#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

grep -Fq '"left_gripper_close": bool(msg.left_gripper_close)' \
  "$ROOT/scripts/vr_pose_udp_ingress.py"
grep -Fq '"right_gripper_close": bool(msg.right_gripper_close)' \
  "$ROOT/scripts/vr_pose_udp_ingress.py"
grep -Fq 'sim_gripper_adapter.py' "$ROOT/scripts/start_isaac_vr_targets.sh"
grep -Fq '"/r1pro/sim/vr_frame"' "$ROOT/scripts/sim_gripper_adapter.py"
grep -Fq '"/isaac/joint_states"' "$ROOT/scripts/sim_gripper_adapter.py"
grep -Fq '"/isaac/joint_command"' "$ROOT/scripts/sim_gripper_adapter.py"
grep -Fq 'left_gripper_joint2' "$ROOT/scripts/sim_gripper_adapter.py"
grep -Fq 'right_gripper_joint2' "$ROOT/scripts/sim_gripper_adapter.py"
grep -Fq 'R1PRO_SIM_GRIPPER_OPEN_TARGET_M:=0.05' "$ROOT/config/bridge.env"

echo "Simulation VR gripper wiring OK"
