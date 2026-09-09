#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/experiment.env"

ISAAC_PYTHON="${ISAAC_PYTHON:-/home/lixiang/miniconda3/envs/isaaclab/bin/python}"
BASELINE_RUNTIME="$R1PRO_BASELINE_ROOT/scripts/isaac_r1pro_runtime.py"
STAGE="$R1PRO_BASELINE_ROOT/$R1PRO_SHARED_USD_REL"

for required in "$ISAAC_PYTHON" "$BASELINE_RUNTIME" "$STAGE"; do
  if [[ ! -e "$required" ]]; then
    echo "[ERROR] Missing required path: $required" >&2
    exit 1
  fi
done

mkdir -p "$ROOT/cache/isaac" "$ROOT/logs/isaac_ros"
exec 9>"$ROOT/cache/isaac/instance.lock"
if ! flock -n 9; then
  echo "[ERROR] Isaac is already running for the mobile-base experiment." >&2
  exit 1
fi

export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID
export ROS_LOG_DIR="$ROOT/logs/isaac_ros"

ISAAC_PREFIX="$(cd "$(dirname "$ISAAC_PYTHON")/.." && pwd)"
ISAAC_ROS_LIB="$ISAAC_PREFIX/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble/lib"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:$ISAAC_ROS_LIB"
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH

echo "[INFO] Starting the validated 18D Isaac baseline from the mobile experiment"
echo "[INFO] Shared USD: $STAGE"
echo "[INFO] Runtime implementation: $BASELINE_RUNTIME"
echo "[WARN] This launcher does not yet enable the 21D mobile OCS2 controller."

exec "$ISAAC_PYTHON" "$BASELINE_RUNTIME"

