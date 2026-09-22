#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/source_env.sh"
exec 9>"$ROOT/cache/locks/ocs2.lock"
flock -n 9 || { echo "[ERROR] Real OCS2 is already running." >&2; exit 1; }

EXPECTED_OVERLAY="$R1PRO_OCS2_REAL_OVERLAY_INSTALL"
if [[ ! -s "$EXPECTED_OVERLAY/lib/ocs2_arm_controller/libocs2_arm_controller.so" ]]; then
  echo "[ERROR] OCS2 real overlay is not built. Run: ./scripts/build_ocs2_real_overlay.sh" >&2
  exit 1
fi
if [[ ! -s "$EXPECTED_OVERLAY/lib/libocs2_mobile_manipulator.a" ]]; then
  echo "[ERROR] OCS2 real mobile-manipulator overlay is not built. Run: ./scripts/build_ocs2_real_overlay.sh" >&2
  exit 1
fi
ACTIVE_OCS2_PREFIX="$(ros2 pkg prefix ocs2_arm_controller 2>/dev/null || true)"
ACTIVE_MOBILE_PREFIX="$(ros2 pkg prefix ocs2_mobile_manipulator 2>/dev/null || true)"
if [[ "$ACTIVE_OCS2_PREFIX" != "$EXPECTED_OVERLAY" ]]; then
  echo "[ERROR] Wrong ocs2_arm_controller prefix: $ACTIVE_OCS2_PREFIX" >&2
  echo "[ERROR] Expected real overlay: $EXPECTED_OVERLAY" >&2
  exit 1
fi
if [[ "$ACTIVE_MOBILE_PREFIX" != "$EXPECTED_OVERLAY" ]]; then
  echo "[ERROR] Wrong ocs2_mobile_manipulator prefix: $ACTIVE_MOBILE_PREFIX" >&2
  echo "[ERROR] Expected real overlay: $EXPECTED_OVERLAY" >&2
  exit 1
fi
echo "[PASS] Using module-owned OCS2 real overlay: $ACTIVE_OCS2_PREFIX"

for topic in /r1pro/real/odom /isaac/joint_states; do
  info="$(timeout 5s ros2 topic info "$topic" 2>&1 || true)"
  grep -Eq 'Publisher count: [1-9]' <<<"$info" || { echo "[ERROR] Start start_real_bridge.sh first; $topic has no publisher." >&2; exit 1; }
done

TASK="$ROOT/cache/runtime/omni_mobile_humble.info"
PROFILE="$ROOT/cache/runtime/robot.mobile.yaml"
CPPAD="$ROOT/cache/ocs2/galaxea_r1pro_omni"
mkdir -p "$CPPAD"
RECOMPILE=false
for name in dynamics_flow_map dynamics_jump_map dynamics_guard_surfaces; do
  [[ -s "$CPPAD/$name/cppad_generated/${name}_lib.so" ]] || RECOMPILE=true
done
sed -E "s/^([[:space:]]*recompileLibraries[[:space:]]+)(true|false)/\1$RECOMPILE/" \
  "$R1PRO_WBC_ROOT/config/omni_mobile_humble.info" >"$TASK"
cat >>"$TASK" <<EOF

; Real-only Pink-style dynamic base reference. The active translation axis is
; released; orthogonal translation and yaw retain their last hold references.
baseReference
{
  activate $R1PRO_BASE_REFERENCE_ENABLED
  stationaryWeights
  {
    (0,0) $R1PRO_BASE_REFERENCE_STATIONARY_X_WEIGHT
    (1,0) $R1PRO_BASE_REFERENCE_STATIONARY_Y_WEIGHT
    (2,0) $R1PRO_BASE_REFERENCE_STATIONARY_YAW_WEIGHT
  }
  forwardBackWeights
  {
    (0,0) 0.0
    (1,0) $R1PRO_BASE_REFERENCE_STATIONARY_Y_WEIGHT
    (2,0) $R1PRO_BASE_REFERENCE_STATIONARY_YAW_WEIGHT
  }
  leftRightWeights
  {
    (0,0) $R1PRO_BASE_REFERENCE_STATIONARY_X_WEIGHT
    (1,0) 0.0
    (2,0) $R1PRO_BASE_REFERENCE_STATIONARY_YAW_WEIGHT
  }
  intentWindowSec        $R1PRO_BASE_REFERENCE_INTENT_WINDOW_SEC
  intentEnterThreshold   $R1PRO_BASE_REFERENCE_ENTER_M
  intentReleaseThreshold $R1PRO_BASE_REFERENCE_RELEASE_M
  stopLinearVelocity     $R1PRO_BASE_REFERENCE_STOP_LINEAR_MPS
  stopAngularVelocity    $R1PRO_BASE_REFERENCE_STOP_ANGULAR_RPS
  stopSettleTime         $R1PRO_BASE_REFERENCE_SETTLE_SEC
}
EOF
sed -e "s|__PROJECT_ROOT__/cache/runtime/omni_mobile_humble.info|$TASK|g" \
    -e "s|__PROJECT_ROOT__/cache/ocs2/galaxea_r1pro_omni|$CPPAD|g" \
    -e 's|base_odom_topic: /r1pro/odom|base_odom_topic: /r1pro/real/odom|' \
    "$R1PRO_WBC_ROOT/config/robot.mobile.yaml" >"$PROFILE"
export OCS2_PLANNING_URDF_DIR="$ROOT/cache/runtime/planning_urdf"
mkdir -p "$OCS2_PLANNING_URDF_DIR"

LAUNCH_PID=""
cleanup() {
  timeout 1s ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' >/dev/null 2>&1 || true
  [[ -n "$LAUNCH_PID" ]] && kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true
  [[ -n "$LAUNCH_PID" ]] && wait "$LAUNCH_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

setsid python3 -m r1pro_real_bridge.sequential_launch \
  robot:=galaxea_r1pro hardware:=isaac launch_mode:=control_only \
  enable_body:=false enable_gripper:=false enable_arms_target_manager:=false \
  robot_profile:="$PROFILE" &
LAUNCH_PID=$!

deadline=$((SECONDS + 600))
until timeout 5s ros2 control list_controllers 2>/dev/null | sed $'s/\033\\[[0-9;]*m//g' | \
  awk '$1=="ocs2_arm_controller" && $NF=="active" {ok=1} END {exit !ok}'; do
  kill -0 "$LAUNCH_PID" 2>/dev/null || { echo "[ERROR] OCS2 launch exited." >&2; exit 1; }
  (( SECONDS < deadline )) || { echo "[ERROR] OCS2 controller startup timed out." >&2; exit 1; }
  sleep 1
done
echo "[INFO] OCS2 controller is active; allowing ${R1PRO_OCS2_SETTLE_SECONDS}s for odom/DDS discovery"
sleep "$R1PRO_OCS2_SETTLE_SECONDS"
echo "[PASS] Real 21D controller is loaded; FSM transitions are owned by start_real_bridge.sh"
echo "[INFO] mode2 keeps FSM=2 HOLD; mode0 target handshake will request a fresh FSM=3 session"
wait "$LAUNCH_PID"
