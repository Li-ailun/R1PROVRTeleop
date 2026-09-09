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

export ROS_DOMAIN_ID=193
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$ROOT/logs/21d_closed_loop"
export R1PRO_TARGET_ISAAC_UDP_PORT=49352
export R1PRO_TARGET_ROS_UDP_PORT=49353
mkdir -p "$ROS_LOG_DIR" "$ROOT/cache/runtime" "$ROOT/cache/ocs2/galaxea_r1pro_omni"
exec 9>"$ROOT/cache/21d_closed_loop.lock"
if ! flock -n 9; then
  echo "[FAIL] another isolated 21D closed-loop test is running" >&2
  exit 1
fi

RUNTIME_TASK="$ROOT/cache/runtime/omni_mobile_humble.info"
RUNTIME_PROFILE="$ROOT/cache/runtime/robot.mobile.yaml"
TEST_LOG="$ROS_LOG_DIR/launch_$$.log"
sed -E \
  's/^([[:space:]]*recompileLibraries[[:space:]]+)(true|false)/\1false/' \
  "$ROOT/config/omni_mobile_humble.info" > "$RUNTIME_TASK"
sed "s|__PROJECT_ROOT__|$ROOT|g" "$ROOT/config/robot.mobile.yaml" > "$RUNTIME_PROFILE"

PIDS=()
LAUNCH_PID=""
cleanup() {
  if [[ -n "$LAUNCH_PID" ]]; then
    kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true
  fi
  for pid in "${PIDS[@]}"; do
    kill -INT "$pid" 2>/dev/null || true
  done
  [[ -n "$LAUNCH_PID" ]] && wait "$LAUNCH_PID" 2>/dev/null || true
  for pid in "${PIDS[@]}"; do
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

python3 "$ROOT/scripts/mock_21d_closed_loop_plant.py" >"$ROS_LOG_DIR/plant_$$.log" 2>&1 &
PIDS+=("$!")
python3 "$ROOT/scripts/base_cmd_vel_watchdog.py" >"$ROS_LOG_DIR/watchdog_$$.log" 2>&1 &
PIDS+=("$!")
python3 "$ROOT/scripts/isaac_target_ros_bridge.py" >"$ROS_LOG_DIR/bridge_$$.log" 2>&1 &
PIDS+=("$!")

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
for _ in $(seq 1 120); do
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "[FAIL] controller launch exited" >&2
    tail -100 "$TEST_LOG" >&2
    exit 1
  fi
  if grep -q 'Configured and activated.*ocs2_arm_controller' "$TEST_LOG"; then
    ACTIVE=true
    break
  fi
  sleep 1
done
if [[ "$ACTIVE" != true ]]; then
  echo "[FAIL] controller activation timeout" >&2
  tail -100 "$TEST_LOG" >&2
  exit 1
fi

python3 "$ROOT/scripts/test_21d_closed_loop.py"

if rg -n 'what\(\):|NaN|numerical instability|Segmentation fault' "$TEST_LOG"; then
  echo "[FAIL] controller log contains a numerical/runtime failure" >&2
  exit 1
fi
echo "[PASS] controller log contains no numerical/runtime failure"
