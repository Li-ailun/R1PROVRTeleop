#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/real_mode.sh"
real_mode "$@"
source "$ROOT/scripts/source_env.sh"
lock_real_mode "$ROOT/cache/locks" ocs2

EXPECTED_ARM_PREFIX="$R1PRO_WBC_ROOT/ros_ws/install/ocs2_arm_controller"
EXPECTED_MOBILE_PREFIX="$R1PRO_WBC_ROOT/ros_ws/install/ocs2_mobile_manipulator"
if [[ ! -s "$EXPECTED_ARM_PREFIX/lib/ocs2_arm_controller/libocs2_arm_controller.so" ]]; then
  echo "[ERROR] Canonical OCS2 controller is not built. Run: $R1PRO_WBC_ROOT/scripts/build_overlay.sh" >&2
  exit 1
fi
if [[ ! -s "$EXPECTED_MOBILE_PREFIX/lib/libocs2_mobile_manipulator.a" ]]; then
  echo "[ERROR] Canonical mobile-manipulator package is not built. Run: $R1PRO_WBC_ROOT/scripts/build_overlay.sh" >&2
  exit 1
fi
ACTIVE_OCS2_PREFIX="$(ros2 pkg prefix ocs2_arm_controller 2>/dev/null || true)"
ACTIVE_MOBILE_PREFIX="$(ros2 pkg prefix ocs2_mobile_manipulator 2>/dev/null || true)"
if [[ "$ACTIVE_OCS2_PREFIX" != "$EXPECTED_ARM_PREFIX" ]]; then
  echo "[ERROR] Wrong ocs2_arm_controller prefix: $ACTIVE_OCS2_PREFIX" >&2
  echo "[ERROR] Expected canonical FiveAges package: $EXPECTED_ARM_PREFIX" >&2
  exit 1
fi
if [[ "$ACTIVE_MOBILE_PREFIX" != "$EXPECTED_MOBILE_PREFIX" ]]; then
  echo "[ERROR] Wrong ocs2_mobile_manipulator prefix: $ACTIVE_MOBILE_PREFIX" >&2
  echo "[ERROR] Expected canonical FiveAges package: $EXPECTED_MOBILE_PREFIX" >&2
  exit 1
fi
echo "[PASS] Using canonical FiveAges OCS2 source: $ACTIVE_OCS2_PREFIX"

if [[ "$FIXED_BASE" == true ]]; then
  topics=(/r1pro/real/fixed/joint_states)
else
  topics=(/r1pro/real/odom /isaac/joint_states)
fi
for topic in "${topics[@]}"; do
  info="$(timeout 5s ros2 topic info "$topic" 2>&1 || true)"
  grep -Eq 'Publisher count: [1-9]' <<<"$info" || { echo "[ERROR] Start the matching $DIMENSION bridge first. $topic has no publisher." >&2; exit 1; }
done

if [[ "$FIXED_BASE" == true ]]; then
  FIXED_ROOT="$ROOT/../fiveages_r1pro_legubiao_humble_18d_three_target_wbc"
  RUNTIME="$ROOT/cache/runtime/fixed_18d"
  PROFILE="$RUNTIME/robot.fixed.yaml"
  python3 "$FIXED_ROOT/scripts/render_fixed_profile.py" "$R1PRO_WBC_ROOT" "$RUNTIME" \
    --baseline "$R1PRO_BASELINE_ROOT" --library "$ROOT/cache/ocs2/galaxea_r1pro_fixed_18d"
  echo "[INFO] 18D fixed base. Three targets, elbow entry reference and torso workspace enabled."
else
  RUNTIME="$ROOT/cache/runtime"
  TASK="$ROOT/cache/runtime/omni_mobile_humble.info"
  PROFILE="$ROOT/cache/runtime/robot.mobile.yaml"
  CPPAD="$ROOT/cache/ocs2/galaxea_r1pro_omni"
  mkdir -p "$CPPAD"
  RECOMPILE=false
  for name in dynamics_flow_map dynamics_jump_map dynamics_guard_surfaces; do
    [[ -s "$CPPAD/$name/cppad_generated/${name}_lib.so" ]] || RECOMPILE=true
  done
  DYNAMIC_BASE_REFERENCE_ENABLED="${R1PRO_DYNAMIC_BASE_REFERENCE_ENABLED:-true}"
  "$R1PRO_WBC_ROOT/scripts/render_mobile_task.sh" \
    "$R1PRO_WBC_ROOT/config/omni_mobile_humble.info" "$TASK" \
    "$RECOMPILE" "$DYNAMIC_BASE_REFERENCE_ENABLED"
  if [[ "$DYNAMIC_BASE_REFERENCE_ENABLED" == true ]]; then
    echo "[INFO] Dynamic base reference: ENABLED (default)"
  else
    echo "[INFO] Dynamic base reference: DISABLED; BodyTarget/base command gates remain active"
  fi
  sed -e "s|__PROJECT_ROOT__/cache/runtime/omni_mobile_humble.info|$TASK|g" \
      -e "s|__PROJECT_ROOT__/cache/ocs2/galaxea_r1pro_omni|$CPPAD|g" \
      -e 's|base_odom_topic: /r1pro/odom|base_odom_topic: /r1pro/real/odom|' \
      "$R1PRO_WBC_ROOT/config/robot.mobile.yaml" >"$PROFILE"
fi
export OCS2_PLANNING_URDF_DIR="$RUNTIME/planning_urdf"
mkdir -p "$OCS2_PLANNING_URDF_DIR"

LAUNCH_PID=""
WATCHDOG_PID=""
CLEANED_UP=false
cleanup() {
  if [[ "$CLEANED_UP" == true ]]; then
    return
  fi
  CLEANED_UP=true
  # Stop MPC before the optional 21D command-line zero can block on DDS.
  [[ -n "$LAUNCH_PID" ]] && kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || true
  if [[ "$FIXED_BASE" == false ]]; then
    timeout 1s ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
      '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' >/dev/null 2>&1 || true
  fi
  if [[ -n "$LAUNCH_PID" ]]; then
    for _ in {1..20}; do
      kill -0 -- "-$LAUNCH_PID" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || true
  fi
  [[ -n "$LAUNCH_PID" ]] && wait "$LAUNCH_PID" 2>/dev/null || true
  [[ -n "$WATCHDOG_PID" ]] && kill -TERM "$WATCHDOG_PID" 2>/dev/null || true
  [[ -n "$WATCHDOG_PID" ]] && wait "$WATCHDOG_PID" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

setsid python3 -m r1pro_real_bridge.sequential_launch \
  robot:=galaxea_r1pro hardware:=isaac launch_mode:=control_only \
  enable_body:=false enable_gripper:=false enable_arms_target_manager:=false \
  robot_profile:="$PROFILE" &
LAUNCH_PID=$!
python3 -m r1pro_real_bridge.ocs2_emergency_stop --ros-args \
  -p supervisor_pid:="$$" &
WATCHDOG_PID=$!

deadline=$((SECONDS + 600))
until timeout 5s ros2 control list_controllers 2>/dev/null | sed $'s/\033\\[[0-9;]*m//g' | \
  awk '$1=="ocs2_arm_controller" && $NF=="active" {ok=1} END {exit !ok}'; do
  kill -0 "$LAUNCH_PID" 2>/dev/null || { echo "[ERROR] OCS2 launch exited." >&2; exit 1; }
  (( SECONDS < deadline )) || { echo "[ERROR] OCS2 controller startup timed out." >&2; exit 1; }
  sleep 1
done
echo "[INFO] OCS2 controller is active; allowing ${R1PRO_OCS2_SETTLE_SECONDS}s for DDS discovery"
sleep "$R1PRO_OCS2_SETTLE_SECONDS"
echo "[PASS] Real $DIMENSION controller is loaded; FSM transitions are owned by start_real_bridge.sh"
echo "[INFO] mode2 keeps FSM=2 HOLD; mode0 target handshake will request a fresh FSM=3 session"
wait "$LAUNCH_PID"
