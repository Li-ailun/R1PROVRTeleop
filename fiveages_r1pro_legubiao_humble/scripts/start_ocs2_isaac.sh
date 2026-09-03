#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source /opt/ros/humble/setup.bash
source "$ROOT/ros_ws/install/setup.bash"
set -u

mkdir -p "$ROOT/cache/locks" "$ROOT/cache/runtime"
exec 9>"$ROOT/cache/locks/ocs2_isaac.lock"
if ! flock -n 9; then
  echo "[ERROR] FiveAges R1 Pro OCS2 controller is already running." >&2
  echo "Stop the existing controller with Ctrl+C before starting another one." >&2
  exit 1
fi

export ROS_LOG_DIR="$ROOT/logs/ros"
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=87
mkdir -p "$ROS_LOG_DIR" "$ROOT/cache/ocs2/galaxea_r1pro_description"

# Keep the committed task/profile files portable and generate absolute runtime
# paths locally.  A clean clone has no CppAD cache, so compile once; subsequent
# launches load the generated libraries without rebuilding them.
RUNTIME_TASK="$ROOT/cache/runtime/fixed_base_humble.info"
RUNTIME_PROFILE="$ROOT/cache/runtime/robot.local.yaml"
CPPAD_ROOT="$ROOT/cache/ocs2/galaxea_r1pro_description"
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
  "$ROOT/config/fixed_base_humble.info" > "$RUNTIME_TASK"
sed "s|__PROJECT_ROOT__|$ROOT|g" \
  "$ROOT/config/robot.local.yaml" > "$RUNTIME_PROFILE"

if [[ "$RECOMPILE" == true ]]; then
  echo "[INFO] CppAD cache is absent; generating it during this first launch."
else
  echo "[INFO] Reusing the existing CppAD cache."
fi

python3 "$ROOT/scripts/isaac_target_ros_bridge.py" &
TARGET_BRIDGE_PID=$!
sleep 0.3
if ! kill -0 "$TARGET_BRIDGE_PID" 2>/dev/null; then
  wait "$TARGET_BRIDGE_PID" || true
  echo "[ERROR] Isaac target ROS bridge failed during startup." >&2
  exit 1
fi
echo "[INFO] Isaac target ROS bridge is running (pid=$TARGET_BRIDGE_PID)"
echo "[INFO] After controllers become active, enter OCS2 with:"
echo "[INFO]   ros2 topic pub --once /fsm_command std_msgs/msg/Int32 '{data: 3}'"
cleanup() {
  kill "$TARGET_BRIDGE_PID" 2>/dev/null || true
  wait "$TARGET_BRIDGE_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

ros2 launch ocs2_arm_controller split_body.launch.py \
  robot:=galaxea_r1pro \
  hardware:=isaac \
  launch_mode:=control_only \
  enable_body:=false \
  enable_gripper:=false \
  enable_arms_target_manager:=true \
  robot_profile:="$RUNTIME_PROFILE"
