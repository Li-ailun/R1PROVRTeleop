#!/usr/bin/env bash
set -Ee -o pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/bridge.env"

# Prepare the ROS Python environment for the module-local streaming bridge.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1090
source "$R1PRO_WBC_BASELINE/config/experiment.env"
# shellcheck disable=SC1090
source "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash"
# shellcheck disable=SC1090
source "$R1PRO_WBC_BASELINE/ros_ws/install/setup.bash"
set -u
export R1PRO_WBC_BASELINE ROS_DOMAIN_ID ROS_LOCALHOST_ONLY

# The module-local bridge must own Isaac's real target transport:
#   Isaac listens on 49152 and sends target updates to 49153.
# Apply these values to this child only, before displacing the frozen bridge.
R1PRO_TARGET_ROS_UDP_PORT=49153 \
R1PRO_TARGET_ISAAC_UDP_PORT=49152 \
  python3 "$ROOT/scripts/isaac_target_ros_stream_bridge.py" &
STREAM_BRIDGE_PID=$!

# The module-local streaming bridge is the sole target owner in VR mode.  It
# accepts both VR-driven and mouse-driven Isaac sphere updates, then publishes
# immediate Pose targets to OCS2.  Do not start the baseline Path/MoveL bridge.
export R1PRO_DISABLE_TARGET_BRIDGE=true
cleanup() {
  kill -INT "$STREAM_BRIDGE_PID" 2>/dev/null || true
  wait "$STREAM_BRIDGE_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

"$R1PRO_WBC_BASELINE/scripts/start_ocs2_mobile.sh"
