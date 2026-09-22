#!/usr/bin/env bash
set -Ee -o pipefail

MODULE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$MODULE_ROOT/config/bridge.env"
source "$R1PRO_WBC_BASELINE/config/experiment.env"
ROOT="$R1PRO_WBC_BASELINE"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ ! -f "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash" ]]; then
  echo "[ERROR] Missing validated 18D underlay: $R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash" >&2
  exit 1
fi
if [[ ! -f "$ROOT/ros_ws/install/setup.bash" ]]; then
  echo "[ERROR] Mobile overlay is not built. Run: ./scripts/build_overlay.sh" >&2
  exit 1
fi
# shellcheck disable=SC1090
source "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash"
# shellcheck disable=SC1090
source "$ROOT/ros_ws/install/setup.bash"
export R1PRO_OCS2_SIM_OVERLAY_INSTALL="$MODULE_ROOT/cache/ocs2_sim_overlay/install"
if [[ ! -f "$R1PRO_OCS2_SIM_OVERLAY_INSTALL/setup.bash" ]]; then
  echo "[ERROR] Isaac OCS2 overlay is not built. Run: ./scripts/build_ocs2_sim_overlay.sh" >&2
  exit 1
fi
source "$R1PRO_OCS2_SIM_OVERLAY_INSTALL/setup.bash"

export ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID
export ROS_LOG_DIR="$ROOT/logs/ros"
mkdir -p "$ROS_LOG_DIR" "$ROOT/cache/locks" "$ROOT/cache/runtime"

# robot_common_launch keys its planning-URDF cache only from top-level xacro
# mappings, not from the contents of included component xacros.  Rebuild this
# experiment's generated URDF on every launch so a torso-mount update cannot
# silently reuse an older geometry from /tmp.
export OCS2_PLANNING_URDF_DIR="$ROOT/cache/runtime/planning_urdf"
mkdir -p "$OCS2_PLANNING_URDF_DIR"
find "$OCS2_PLANNING_URDF_DIR" -type f -name '*.urdf' -delete

PACKAGE_PREFIX="$(ros2 pkg prefix ocs2_arm_controller)"
MOBILE_PREFIX="$(ros2 pkg prefix ocs2_mobile_manipulator)"
EXPECTED_PREFIX="$R1PRO_OCS2_SIM_OVERLAY_INSTALL"
if [[ "$PACKAGE_PREFIX" != "$EXPECTED_PREFIX" ]]; then
  echo "[ERROR] Wrong ocs2_arm_controller overlay selected:" >&2
  echo "        actual:   $PACKAGE_PREFIX" >&2
  echo "        expected: $EXPECTED_PREFIX" >&2
  exit 1
fi
if [[ "$MOBILE_PREFIX" != "$EXPECTED_PREFIX" ]]; then
  echo "[ERROR] Wrong ocs2_mobile_manipulator overlay selected:" >&2
  echo "        actual:   $MOBILE_PREFIX" >&2
  echo "        expected: $EXPECTED_PREFIX" >&2
  exit 1
fi

exec 9>"$ROOT/cache/locks/ocs2_mobile.lock"
if ! flock -n 9; then
  echo "[ERROR] The 21D OCS2 mobile controller is already running." >&2
  exit 1
fi

ROS_GRAPH_TIMEOUT="${R1PRO_ROS_GRAPH_TIMEOUT:-15}"

# On a busy Isaac workstation the ROS 2 daemon can need several seconds to
# answer even when DDS discovery is already complete.  Capture the response so
# a slow CLI lookup is not misreported as a missing Isaac endpoint.
ODOM_INFO="$(timeout "${ROS_GRAPH_TIMEOUT}s" ros2 topic info /r1pro/odom 2>&1 || true)"
if ! grep -Eq 'Publisher count: [1-9]' <<<"$ODOM_INFO"; then
  echo "[ERROR] /r1pro/odom has no publisher." >&2
  echo "        Start ./scripts/start_isaac_mobile_base.sh in terminal 1 first." >&2
  if [[ -n "$ODOM_INFO" ]]; then
    echo "        ros2 topic info reported:" >&2
    sed 's/^/          /' <<<"$ODOM_INFO" >&2
  fi
  exit 1
fi
CMD_VEL_INFO="$(timeout "${ROS_GRAPH_TIMEOUT}s" ros2 topic info /cmd_vel 2>&1 || true)"
if ! grep -Eq 'Subscription count: [1-9]' <<<"$CMD_VEL_INFO"; then
  echo "[ERROR] /cmd_vel has no Isaac subscriber." >&2
  if [[ -n "$CMD_VEL_INFO" ]]; then
    echo "        ros2 topic info reported:" >&2
    sed 's/^/          /' <<<"$CMD_VEL_INFO" >&2
  fi
  exit 1
fi

RUNTIME_TASK="$ROOT/cache/runtime/omni_mobile_humble.info"
RUNTIME_PROFILE="$ROOT/cache/runtime/robot.mobile.yaml"
CPPAD_ROOT="$ROOT/cache/ocs2/galaxea_r1pro_omni"
TARGET_BRIDGE="$ROOT/scripts/isaac_target_ros_bridge.py"
DISABLE_TARGET_BRIDGE="${R1PRO_DISABLE_TARGET_BRIDGE:-false}"
mkdir -p "$CPPAD_ROOT"
if [[ "$DISABLE_TARGET_BRIDGE" != true && ! -x "$TARGET_BRIDGE" ]]; then
  echo "[ERROR] Missing executable three-target bridge: $TARGET_BRIDGE" >&2
  exit 1
fi

CPPAD_LIBRARIES=(
  "$CPPAD_ROOT/dynamics_flow_map/cppad_generated/dynamics_flow_map_lib.so"
  "$CPPAD_ROOT/dynamics_jump_map/cppad_generated/dynamics_jump_map_lib.so"
  "$CPPAD_ROOT/dynamics_guard_surfaces/cppad_generated/dynamics_guard_surfaces_lib.so"
)
RECOMPILE=false
for library in "${CPPAD_LIBRARIES[@]}"; do
  if [[ ! -s "$library" ]]; then
    RECOMPILE=true
    break
  fi
done

sed -E \
  "s/^([[:space:]]*recompileLibraries[[:space:]]+)(true|false)/\\1$RECOMPILE/" \
  "$ROOT/config/omni_mobile_humble.info" > "$RUNTIME_TASK"
cat >>"$RUNTIME_TASK" <<EOF

; Isaac-only copy of the validated Pink-style dynamic base reference.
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
sed "s|__PROJECT_ROOT__|$ROOT|g" \
  "$ROOT/config/robot.mobile.yaml" > "$RUNTIME_PROFILE"

# Clear a potentially latched test command before controller_manager starts.
timeout 2s ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
  >/dev/null 2>&1 || true

echo "[INFO] Overlay:       $PACKAGE_PREFIX"
echo "[INFO] Base reference: Pink-style dynamic hold enabled=$R1PRO_BASE_REFERENCE_ENABLED"
echo "[INFO] OCS2 model:    21D = base(x,y,yaw) + torso(4) + arms(14)"
echo "[INFO] Base feedback: /r1pro/odom"
echo "[INFO] Base command:  OCS2 -> /cmd_vel -> Isaac (direct)"
echo "[INFO] Targets:       Isaac left/right/body -> synchronized triple -> OCS2"
if [[ "$RECOMPILE" == true ]]; then
  echo "[INFO] First mobile launch: compiling the independent 21D CppAD cache."
else
  echo "[INFO] Reusing the independent 21D CppAD cache."
fi
echo "[INFO] Isaac must finish its fixed reset first; this launcher runs HOLD -> BODY_TRACKING."

TARGET_BRIDGE_PID=""
if [[ "$DISABLE_TARGET_BRIDGE" == true ]]; then
  echo "[INFO] Baseline Path/MoveL target bridge disabled; using external streaming bridge"
else
  python3 "$TARGET_BRIDGE" &
  TARGET_BRIDGE_PID=$!
fi
LAUNCH_PID=""
CLEANED_UP=false
cleanup() {
  if [[ "$CLEANED_UP" == true ]]; then
    return
  fi
  CLEANED_UP=true
  if [[ -n "$LAUNCH_PID" ]]; then
    kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true
  fi
  if [[ -n "$TARGET_BRIDGE_PID" ]]; then
    kill -INT "$TARGET_BRIDGE_PID" 2>/dev/null || true
  fi
  if [[ -n "$LAUNCH_PID" ]]; then
    wait "$LAUNCH_PID" 2>/dev/null || true
    kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || true
  fi
  if [[ -n "$TARGET_BRIDGE_PID" ]]; then
    wait "$TARGET_BRIDGE_PID" 2>/dev/null || true
  fi
  timeout 1s ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
    >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM
sleep 0.3
if [[ -n "$TARGET_BRIDGE_PID" ]] && ! kill -0 "$TARGET_BRIDGE_PID" 2>/dev/null; then
  wait "$TARGET_BRIDGE_PID" || true
  echo "[ERROR] Three-target bridge failed during startup." >&2
  exit 1
fi

setsid ros2 launch ocs2_arm_controller split_body.launch.py \
  robot:=galaxea_r1pro \
  hardware:=isaac \
  launch_mode:=control_only \
  enable_body:=false \
  enable_gripper:=false \
  enable_arms_target_manager:=false \
  robot_profile:="$RUNTIME_PROFILE" &
LAUNCH_PID=$!

if [[ "$RECOMPILE" == true ]]; then
  DEFAULT_CONTROLLER_START_TIMEOUT=600
else
  DEFAULT_CONTROLLER_START_TIMEOUT=90
fi
CONTROLLER_START_TIMEOUT="${R1PRO_CONTROLLER_START_TIMEOUT:-$DEFAULT_CONTROLLER_START_TIMEOUT}"
if [[ ! "$CONTROLLER_START_TIMEOUT" =~ ^[1-9][0-9]*$ ]]; then
  echo "[ERROR] R1PRO_CONTROLLER_START_TIMEOUT must be a positive integer." >&2
  exit 1
fi

echo "[INFO] Waiting up to ${CONTROLLER_START_TIMEOUT}s for ocs2_arm_controller to become active"
CONTROLLER_DEADLINE=$((SECONDS + CONTROLLER_START_TIMEOUT))
CONTROLLER_ACTIVE=false
while (( SECONDS < CONTROLLER_DEADLINE )); do
  if [[ -n "$TARGET_BRIDGE_PID" ]] && ! kill -0 "$TARGET_BRIDGE_PID" 2>/dev/null; then
    echo "[ERROR] Three-target bridge exited during controller startup." >&2
    exit 1
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    wait "$LAUNCH_PID" || true
    echo "[ERROR] OCS2 launch exited before its controller became active." >&2
    exit 1
  fi

  CONTROLLERS="$(timeout 5s ros2 control list_controllers 2>/dev/null || true)"
  # ros2controlcli decorates controller names/states with ANSI colors. Strip
  # those bytes before matching, just like the HOLD verification gate does.
  CONTROLLERS="$(sed $'s/\033\\[[0-9;]*m//g' <<<"$CONTROLLERS")"
  if awk '$1 == "ocs2_arm_controller" && $NF == "active" { found=1 } END { exit !found }' \
      <<<"$CONTROLLERS"; then
    CONTROLLER_ACTIVE=true
    break
  fi
  sleep 1
done

if [[ "$CONTROLLER_ACTIVE" != true ]]; then
  echo "[ERROR] ocs2_arm_controller did not become active within ${CONTROLLER_START_TIMEOUT}s." >&2
  echo "[SAFETY] Stopping the incomplete OCS2 stack and forcing /cmd_vel to zero." >&2
  exit 1
fi
echo "[PASS] ocs2_arm_controller is active; OCS2 launcher startup complete"

echo "[INFO] Capturing the current Isaac reset pose through HOLD before BODY_TRACKING"
python3 "$ROOT/scripts/arm_ocs2_spheres.py" --direct
echo "[PASS] BODY_TRACKING is active; drag LeftTarget, RightTarget, or BodyTarget now"

set +e
if [[ -n "$TARGET_BRIDGE_PID" ]]; then
  wait -n "$TARGET_BRIDGE_PID" "$LAUNCH_PID"
else
  wait "$LAUNCH_PID"
fi
STATUS=$?
set -e
if [[ -n "$TARGET_BRIDGE_PID" ]] && ! kill -0 "$TARGET_BRIDGE_PID" 2>/dev/null && kill -0 "$LAUNCH_PID" 2>/dev/null; then
  echo "[ERROR] Three-target bridge exited; stopping OCS2." >&2
  exit 1
fi
exit "$STATUS"
