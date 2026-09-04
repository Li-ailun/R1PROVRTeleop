#!/usr/bin/env bash
set -Ee -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/experiment.env"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1090
source "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash"
# shellcheck disable=SC1090
source "$ROOT/ros_ws/install/setup.bash"

# Isolate this non-physical integration test from the normal domain 87 session.
export ROS_DOMAIN_ID=188
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$ROOT/logs/m4_mock"
mkdir -p "$ROS_LOG_DIR" "$ROOT/cache/runtime" "$ROOT/cache/ocs2/galaxea_r1pro_omni"
exec 9>"$ROOT/cache/m4_mock_hold.lock"
if ! flock -n 9; then
  echo "[FAIL] another M4 mock test is already running" >&2
  exit 1
fi

RUNTIME_TASK="$ROOT/cache/runtime/omni_mobile_humble.info"
RUNTIME_PROFILE="$ROOT/cache/runtime/robot.mobile.yaml"
TEST_LOG="$ROOT/logs/m4_mock/launch_$$.log"
CPPAD_ROOT="$ROOT/cache/ocs2/galaxea_r1pro_omni"

RECOMPILE=false
for name in dynamics_flow_map dynamics_jump_map dynamics_guard_surfaces; do
  if [[ ! -s "$CPPAD_ROOT/$name/cppad_generated/${name}_lib.so" ]]; then
    RECOMPILE=true
  fi
done
sed -E \
  "s/^([[:space:]]*recompileLibraries[[:space:]]+)(true|false)/\\1$RECOMPILE/" \
  "$ROOT/config/omni_mobile_humble.info" > "$RUNTIME_TASK"
sed "s|__PROJECT_ROOT__|$ROOT|g" "$ROOT/config/robot.mobile.yaml" > "$RUNTIME_PROFILE"

ODOM_PID=""
WATCHDOG_PID=""
LAUNCH_PID=""
cleanup() {
  [[ -n "$LAUNCH_PID" ]] && kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true
  [[ -n "$ODOM_PID" ]] && kill "$ODOM_PID" 2>/dev/null || true
  [[ -n "$WATCHDOG_PID" ]] && kill -INT "$WATCHDOG_PID" 2>/dev/null || true
  [[ -n "$LAUNCH_PID" ]] && wait "$LAUNCH_PID" 2>/dev/null || true
  [[ -n "$LAUNCH_PID" ]] && kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || true
  [[ -n "$ODOM_PID" ]] && wait "$ODOM_PID" 2>/dev/null || true
  [[ -n "$WATCHDOG_PID" ]] && wait "$WATCHDOG_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

ros2 topic pub -r 20 /r1pro/odom nav_msgs/msg/Odometry \
  '{header: {frame_id: odom}, child_frame_id: base_link, pose: {pose: {orientation: {w: 1.0}}}}' \
  >/dev/null 2>&1 &
ODOM_PID=$!
python3 "$ROOT/scripts/base_cmd_vel_watchdog.py" >/dev/null 2>&1 &
WATCHDOG_PID=$!
setsid ros2 launch ocs2_arm_controller split_body.launch.py \
  robot:=galaxea_r1pro \
  hardware:=mock_components \
  launch_mode:=control_only \
  enable_body:=false \
  enable_gripper:=false \
  enable_arms_target_manager:=false \
  robot_profile:="$RUNTIME_PROFILE" \
  >"$TEST_LOG" 2>&1 &
LAUNCH_PID=$!

ACTIVE=false
for _ in $(seq 1 240); do
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "[FAIL] mock launch exited; tail follows" >&2
    tail -80 "$TEST_LOG" >&2
    exit 1
  fi
  if grep -q 'Configured and activated.*ocs2_arm_controller' "$TEST_LOG"; then
    ACTIVE=true
    break
  fi
  sleep 1
done
[[ "$ACTIVE" == true ]] || { tail -80 "$TEST_LOG" >&2; echo "[FAIL] controller activation timeout" >&2; exit 1; }

FSM="$(timeout 5s ros2 topic echo /fsm_state --once)"
grep -Eq 'data:[[:space:]]*2' <<<"$FSM" || { echo "[FAIL] expected HOLD fsm_state=2" >&2; exit 1; }
CONTROLLERS="$(timeout 5s ros2 control list_controllers)"
grep -Eq 'ocs2_arm_controller.*active' <<<"$CONTROLLERS" || {
  echo "[FAIL] controller_manager does not report ocs2_arm_controller active" >&2
  printf '%s\n' "$CONTROLLERS" >&2
  exit 1
}

grep -q 'Mobile base I/O enabled: stateDim=21 inputDim=21 armDim=18' "$TEST_LOG" || {
  echo "[FAIL] 21D dimension confirmation missing" >&2
  tail -100 "$TEST_LOG" >&2
  exit 1
}
CMD="$(timeout 5s ros2 topic echo /cmd_vel --once)" || {
  echo "[FAIL] no HOLD Twist received" >&2
  exit 1
}
if ! awk '/^[[:space:]]+[xyz]:/ {seen=1; v=$2+0; if (v > 1e-9 || v < -1e-9) bad=1} END {exit (!seen || bad)}' \
    <<<"$CMD"; then
  echo "[FAIL] non-zero /cmd_vel observed during HOLD" >&2
  printf '%s\n' "$CMD" >&2
  exit 1
fi

echo "[PASS] type-4 model initialized with stateDim=21 inputDim=21 armDim=18"
echo "[PASS] ocs2_arm_controller activated with mock hardware"
echo "[PASS] FSM remained in HOLD (2)"
echo "[PASS] HOLD emitted only zero Twist"
echo "[PASS] M4 mock integration test complete"
