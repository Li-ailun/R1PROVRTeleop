#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/source_env.sh"
exec 9>"$ROOT/cache/locks/real_bridge.lock"
flock -n 9 || { echo "[ERROR] Real bridge is already running." >&2; exit 1; }

for topic in /localization/odom_results /hdas/feedback_torso /hdas/feedback_arm_left /hdas/feedback_arm_right; do
  info="$(timeout 5s ros2 topic info "$topic" 2>&1 || true)"
  grep -Eq 'Publisher count: [1-9]' <<<"$info" || { echo "[ERROR] $topic has no publisher" >&2; exit 1; }
done

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  for pid in "${PIDS[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT INT TERM

python3 -m r1pro_real_bridge.state_adapter --ros-args \
  -p compensate_body_to_base:="$R1PRO_COMPENSATE_BODY_TO_BASE" \
  -p body_to_base_x:="$R1PRO_BODY_TO_BASE_X" \
  -p body_to_base_y:="$R1PRO_BODY_TO_BASE_Y" & PIDS+=("$!")
python3 -m r1pro_real_bridge.command_adapter --ros-args \
  -p motion_enabled:="$R1PRO_REAL_MOTION_ENABLED" \
  -p dry_run:="$R1PRO_REAL_DRY_RUN" \
  -p max_joint_step_deg:="$R1PRO_MAX_JOINT_STEP_DEG" \
  -p reset_tolerance_deg:="$R1PRO_RESET_TOLERANCE_DEG" \
  -p reset_stable_duration_sec:="$R1PRO_RESET_STABLE_DURATION_SEC" \
  -p reset_timeout_sec:="$R1PRO_RESET_TIMEOUT_SEC" \
  -p reset_max_speed_deg_s:="$R1PRO_RESET_MAX_SPEED_DEG_S" \
  -p ocs_rearm_settle_sec:="$R1PRO_OCS_REARM_SETTLE_SEC" & PIDS+=("$!")
python3 -m r1pro_real_bridge.vr_target_bridge --ros-args \
  -p target_ready_delay_sec:="$R1PRO_VR_TARGET_READY_DELAY_SEC" & PIDS+=("$!")

echo "[PASS] Real bridge processes started (dry_run=$R1PRO_REAL_DRY_RUN, motion_enabled=$R1PRO_REAL_MOTION_ENABLED)"
echo "[INFO] No Isaac process is used; /isaac/joint_* are internal TopicBasedSystem compatibility ports only."
wait -n "${PIDS[@]}"
