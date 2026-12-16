#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/real_mode.sh"
real_mode "$@"
if [[ "$FIXED_BASE" == true ]]; then
  : "${R1PRO_REAL_DRY_RUN:=true}"
fi
source "$ROOT/scripts/source_env.sh"
python3 -c 'from hdas_msg.msg import FeedbackStatus' 2>/dev/null || {
  echo "[ERROR] Missing local hdas_msg safety interface. Run ./scripts/build_vendor_interfaces.sh" >&2
  exit 1
}
lock_real_mode "$ROOT/cache/locks" real_bridge
SAFETY_LOG_DIR="$ROOT/logs/safety"
if [[ "$R1PRO_REAL_DRY_RUN" == true ]]; then
  SAFETY_LOG_DIR="${R1PRO_DRY_RUN_SAFETY_LOG_DIR:-$SAFETY_LOG_DIR}"
fi

topics=(
  /hdas/feedback_torso /hdas/feedback_arm_left /hdas/feedback_arm_right
  /hdas/feedback_gripper_left /hdas/feedback_gripper_right
  /hdas/feedback_status_torso /hdas/feedback_status_arm_left /hdas/feedback_status_arm_right
)
state_args=()
command_args=()
if [[ "$FIXED_BASE" == false ]]; then
  topics+=(/localization/odom_results)
  state_args=(
    -p compensate_body_to_base:="$R1PRO_COMPENSATE_BODY_TO_BASE"
    -p body_to_base_x:="$R1PRO_BODY_TO_BASE_X"
    -p body_to_base_y:="$R1PRO_BODY_TO_BASE_Y"
  )
  command_args=(
    -p base_release_linear_mps:="$R1PRO_BASE_RELEASE_LINEAR_MPS"
    -p base_release_angular_rps:="$R1PRO_BASE_RELEASE_ANGULAR_RPS"
    -p base_release_duration_sec:="$R1PRO_BASE_RELEASE_DURATION_SEC"
    -p base_stop_linear_mps:="$R1PRO_BASE_STOP_LINEAR_MPS"
    -p base_stop_angular_rps:="$R1PRO_BASE_STOP_ANGULAR_RPS"
    -p base_stop_duration_sec:="$R1PRO_BASE_STOP_DURATION_SEC"
  )
fi
for topic in "${topics[@]}"; do
  info="$(timeout 5s ros2 topic info "$topic" 2>&1 || true)"
  grep -Eq 'Publisher count: [1-9]' <<<"$info" || { echo "[ERROR] $topic has no publisher" >&2; exit 1; }
done

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  for pid in "${PIDS[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

python3 -m r1pro_real_bridge.state_adapter --ros-args \
  -p fixed_base:="$FIXED_BASE" "${state_args[@]}" & PIDS+=("$!")
python3 -m r1pro_real_bridge.command_adapter --ros-args \
  -p motion_enabled:="$R1PRO_REAL_MOTION_ENABLED" \
  -p dry_run:="$R1PRO_REAL_DRY_RUN" \
  -p max_joint_step_deg:="$R1PRO_MAX_JOINT_STEP_DEG" \
  -p reset_tolerance_deg:="$R1PRO_RESET_TOLERANCE_DEG" \
  -p reset_stable_duration_sec:="$R1PRO_RESET_STABLE_DURATION_SEC" \
  -p reset_timeout_sec:="$R1PRO_RESET_TIMEOUT_SEC" \
  -p reset_max_speed_deg_s:="$R1PRO_RESET_MAX_SPEED_DEG_S" \
  -p ocs_rearm_settle_sec:="$R1PRO_OCS_REARM_SETTLE_SEC" \
  -p fixed_base:="$FIXED_BASE" "${command_args[@]}" \
  -p safety_history_sec:="$R1PRO_SAFETY_HISTORY_SEC" \
  -p safety_log_dir:="$SAFETY_LOG_DIR" & PIDS+=("$!")
python3 -m r1pro_real_bridge.vr_target_bridge --ros-args \
  -p target_ready_delay_sec:="$R1PRO_VR_TARGET_READY_DELAY_SEC" \
  -p body_horizontal_gate_enabled:="$R1PRO_REAL_BODY_HORIZONTAL_GATE_ENABLED" \
  -p body_gate_window_sec:="$R1PRO_REAL_BODY_GATE_WINDOW_SEC" \
  -p body_gate_activation_m:="$R1PRO_REAL_BODY_GATE_ACTIVATION_M" \
  -p body_gate_enter_ratio:="$R1PRO_REAL_BODY_GATE_ENTER_RATIO" \
  -p body_gate_lateral_enter_ratio:="$R1PRO_REAL_BODY_GATE_LATERAL_ENTER_RATIO" \
  -p body_gate_hold_ratio:="$R1PRO_REAL_BODY_GATE_HOLD_RATIO" \
  -p body_gate_release_m:="$R1PRO_REAL_BODY_GATE_RELEASE_M" & PIDS+=("$!")
python3 -m r1pro_real_bridge.gripper_adapter --ros-args \
  -p motion_enabled:="$R1PRO_REAL_MOTION_ENABLED" \
  -p dry_run:="$R1PRO_REAL_DRY_RUN" \
  -p closed_threshold:="$R1PRO_GRIPPER_CLOSED_THRESHOLD" \
  -p open_threshold:="$R1PRO_GRIPPER_OPEN_THRESHOLD" \
  -p closed_target:="$R1PRO_GRIPPER_CLOSED_TARGET" \
  -p open_target:="$R1PRO_GRIPPER_OPEN_TARGET" \
  -p feedback_timeout_sec:="$R1PRO_GRIPPER_FEEDBACK_TIMEOUT_SEC" \
  -p command_rate_hz:="$R1PRO_GRIPPER_COMMAND_RATE_HZ" \
  -p command_timeout_sec:="$R1PRO_GRIPPER_COMMAND_TIMEOUT_SEC" & PIDS+=("$!")

echo "[PASS] Real $DIMENSION bridge processes started (dry_run=$R1PRO_REAL_DRY_RUN, motion_enabled=$R1PRO_REAL_MOTION_ENABLED)"
if [[ "$FIXED_BASE" == true ]]; then
  echo "[INFO] Fixed base. Only torso, arms and grippers. No localization or chassis I/O."
else
  echo "[INFO] No Isaac process is used. /isaac/joint_* are internal compatibility ports."
fi
wait -n "${PIDS[@]}"
