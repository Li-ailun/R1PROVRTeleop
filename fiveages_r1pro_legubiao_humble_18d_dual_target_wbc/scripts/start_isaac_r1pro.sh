#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ISAAC_PYTHON="${ISAAC_PYTHON:-/home/lixiang/miniconda3/envs/isaaclab/bin/python}"

mkdir -p "$ROOT/cache/isaac"
exec 9>"$ROOT/cache/isaac/instance.lock"
if ! flock -n 9; then
  echo "[ERROR] FiveAges R1 Pro Isaac is already running for this experiment." >&2
  exit 1
fi

export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=87
export ROS_LOG_DIR="$ROOT/logs/isaac_ros"
ISAAC_PREFIX="$(cd "$(dirname "$ISAAC_PYTHON")/.." && pwd)"
ISAAC_ROS_LIB="$ISAAC_PREFIX/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble/lib"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:$ISAAC_ROS_LIB"
# Isaac's Python is 3.11; a sourced Humble Python 3.10 overlay must not shadow
# the bridge's bundled runtime.
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
mkdir -p "$ROS_LOG_DIR" "$ROOT/cache/isaac"

echo "[INFO] Starting FiveAges R1 Pro Isaac target-gizmo experiment"
echo "[INFO] Stage targets: /World/OCS2Targets/{LeftTarget,RightTarget}"
echo "[INFO] Dark target = waiting for OCS2 current pose; bright target = ready"
echo "[INFO] In Isaac: select a target, W=translate, E=rotate, F=focus"

exec "$ISAAC_PYTHON" "$ROOT/scripts/isaac_r1pro_runtime.py"
