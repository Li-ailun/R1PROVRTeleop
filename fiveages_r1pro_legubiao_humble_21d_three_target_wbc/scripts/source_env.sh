#!/usr/bin/env bash

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "[ERROR] Source this script instead of executing it:" >&2
  echo "        source ./scripts/source_env.sh" >&2
  exit 2
fi

R1PRO_MOBILE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$R1PRO_MOBILE_ROOT/config/experiment.env"

export R1PRO_MOBILE_ROOT
export R1PRO_BASELINE_ROOT
export R1PRO_MODEL_ROOT
export R1PRO_SHARED_USD="$R1PRO_MODEL_ROOT/$R1PRO_SHARED_USD_REL"
export ROS_DOMAIN_ID
export ROS_LOCALHOST_ONLY

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ ! -f "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash" ]]; then
  echo "[ERROR] Missing validated baseline underlay:" >&2
  echo "        $R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash" >&2
  return 1
fi
# shellcheck disable=SC1090
source "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash"

if [[ -f "$R1PRO_MOBILE_ROOT/ros_ws/install/setup.bash" ]]; then
  # shellcheck disable=SC1090
  source "$R1PRO_MOBILE_ROOT/ros_ws/install/setup.bash"
fi

export ROS_LOG_DIR="$R1PRO_MOBILE_ROOT/logs/ros"
mkdir -p "$ROS_LOG_DIR"

echo "[INFO] Mobile experiment: $R1PRO_MOBILE_ROOT"
echo "[INFO] Baseline underlay:  $R1PRO_BASELINE_ROOT"
echo "[INFO] Model asset root:   $R1PRO_MODEL_ROOT"
echo "[INFO] Shared USD:         $R1PRO_SHARED_USD"
echo "[INFO] ROS domain:         $ROS_DOMAIN_ID (localhost only: $ROS_LOCALHOST_ONLY)"
