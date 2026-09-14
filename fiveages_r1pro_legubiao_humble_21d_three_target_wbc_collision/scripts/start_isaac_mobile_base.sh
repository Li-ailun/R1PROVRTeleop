#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/experiment.env"

ISAAC_PYTHON="${ISAAC_PYTHON:-/home/lixiang/miniconda3/envs/isaaclab/bin/python}"
ISAAC_RUNTIME="$ROOT/scripts/isaac_mobile_base_runtime.py"
ROS_BRIDGE="$ROOT/scripts/base_pose_ros_bridge.py"
export R1PRO_SHARED_USD="$R1PRO_MODEL_ROOT/$R1PRO_SHARED_USD_REL"
export R1PRO_BODY_WORKSPACE_CONFIG="$ROOT/config/omni_mobile_humble.info"
export R1PRO_BASE_POSE_UDP_PORT=49155

for required in "$ISAAC_PYTHON" "$ISAAC_RUNTIME" "$ROS_BRIDGE" "$R1PRO_SHARED_USD"; do
  if [[ ! -e "$required" ]]; then
    echo "[ERROR] Missing required path: $required" >&2
    exit 1
  fi
done

mkdir -p "$ROOT/cache/isaac" "$ROOT/logs/isaac_ros" "$ROOT/logs/ros"
exec 9>"$ROOT/cache/isaac/mobile_instance.lock"
if ! flock -n 9; then
  echo "[ERROR] Mobile-base Isaac runtime is already running." >&2
  exit 1
fi

export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID

# Start the Humble Python 3.10 UDP-to-ROS bridge before sanitizing the Isaac
# Python 3.11 environment.
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
export ROS_LOG_DIR="$ROOT/logs/ros"
python3 "$ROS_BRIDGE" &
ROS_BRIDGE_PID=$!

ISAAC_PID=""
cleanup() {
  if [[ -n "$ISAAC_PID" ]]; then
    kill "$ISAAC_PID" 2>/dev/null || true
  fi
  kill "$ROS_BRIDGE_PID" 2>/dev/null || true
  wait "$ROS_BRIDGE_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

sleep 0.3
if ! kill -0 "$ROS_BRIDGE_PID" 2>/dev/null; then
  wait "$ROS_BRIDGE_PID" || true
  echo "[ERROR] Base-pose ROS bridge failed during startup." >&2
  exit 1
fi

export ROS_LOG_DIR="$ROOT/logs/isaac_ros"
ISAAC_PREFIX="$(cd "$(dirname "$ISAAC_PYTHON")/.." && pwd)"
ISAAC_ROS_LIB="$ISAAC_PREFIX/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble/lib"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:$ISAAC_ROS_LIB"
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH

echo "[INFO] Starting R1 Pro mobile-base M3 runtime"
echo "[INFO] Shared USD: $R1PRO_SHARED_USD"
echo "[INFO] Commands: /cmd_vel"
echo "[INFO] Feedback: /r1pro/base_pose, /r1pro/odom"
echo "[INFO] Targets: /World/OCS2Targets/{LeftTarget,RightTarget} (session-only)"
echo "[INFO] In Isaac: select LeftTarget, RightTarget, or BodyTarget; W=translate, E=rotate, F=focus"
echo "[WARN] OCS2 is not started by this launcher."

"$ISAAC_PYTHON" "$ISAAC_RUNTIME" &
ISAAC_PID=$!
wait "$ISAAC_PID"
ISAAC_STATUS=$?
ISAAC_PID=""
exit "$ISAAC_STATUS"
