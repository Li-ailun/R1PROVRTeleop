#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/experiment.env"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ ! -f "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash" ]]; then
  echo "[ERROR] Missing baseline ROS underlay: $R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash" >&2
  exit 1
fi
# shellcheck disable=SC1090
source "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash"
set -u

BASE_TASK="$R1PRO_BASELINE_ROOT/config/fixed_base_humble.info"
BASE_PROFILE="$R1PRO_BASELINE_ROOT/config/robot.local.yaml"
TARGET_BRIDGE="$R1PRO_BASELINE_ROOT/scripts/isaac_target_ros_bridge.py"
for required in "$BASE_TASK" "$BASE_PROFILE" "$TARGET_BRIDGE"; do
  if [[ ! -f "$required" ]]; then
    echo "[ERROR] Missing baseline file: $required" >&2
    exit 1
  fi
done

mkdir -p "$ROOT/cache/locks" "$ROOT/cache/runtime" "$ROOT/logs/ros"
exec 9>"$ROOT/cache/locks/ocs2_18d_baseline.lock"
if ! flock -n 9; then
  echo "[ERROR] The 18D baseline controller is already running from this experiment." >&2
  exit 1
fi

export ROS_LOG_DIR="$ROOT/logs/ros"
export ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID

RUNTIME_TASK="$ROOT/cache/runtime/fixed_base_humble.info"
RUNTIME_PROFILE="$ROOT/cache/runtime/robot.local.yaml"
CPPAD_ROOT="$ROOT/cache/ocs2/galaxea_r1pro_description"
mkdir -p "$CPPAD_ROOT"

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
  "$BASE_TASK" > "$RUNTIME_TASK"
sed "s|__PROJECT_ROOT__|$ROOT|g" "$BASE_PROFILE" > "$RUNTIME_PROFILE"

python3 "$TARGET_BRIDGE" &
TARGET_BRIDGE_PID=$!
cleanup() {
  kill "$TARGET_BRIDGE_PID" 2>/dev/null || true
  wait "$TARGET_BRIDGE_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

sleep 0.3
if ! kill -0 "$TARGET_BRIDGE_PID" 2>/dev/null; then
  wait "$TARGET_BRIDGE_PID" || true
  echo "[ERROR] Baseline Isaac target bridge failed during startup." >&2
  exit 1
fi

echo "[INFO] Starting validated fixed-base 18D baseline"
echo "[INFO] Runtime task: $RUNTIME_TASK"
echo "[INFO] Runtime cache: $CPPAD_ROOT"
echo "[WARN] This is a regression baseline; it does not command the mobile base."

ros2 launch ocs2_arm_controller split_body.launch.py \
  robot:=galaxea_r1pro \
  hardware:=isaac \
  launch_mode:=control_only \
  enable_body:=false \
  enable_gripper:=false \
  enable_arms_target_manager:=true \
  robot_profile:="$RUNTIME_PROFILE"

