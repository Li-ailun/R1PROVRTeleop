#!/usr/bin/env bash
set -Ee -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/bridge.env"
BASE_ENV="$R1PRO_WBC_BASELINE/config/experiment.env"
[[ -f "$BASE_ENV" ]] || { echo "[ERROR] Missing baseline: $R1PRO_WBC_BASELINE" >&2; exit 1; }
# shellcheck disable=SC1090
source "$BASE_ENV"

export R1PRO_WBC_BASELINE ROS_DOMAIN_ID ROS_LOCALHOST_ONLY
export R1PRO_VR_LEFT_POSITION_SCALE R1PRO_VR_RIGHT_POSITION_SCALE
export R1PRO_VR_HEAD_POSITION_SCALE R1PRO_VR_ORIENTATION_SCALE
export R1PRO_VR_OCS2_TARGET_RATE_HZ
export R1PRO_SIM_GRIPPER_THRESHOLD_M R1PRO_SIM_GRIPPER_CLOSED_TARGET_M
export R1PRO_SIM_GRIPPER_OPEN_TARGET_M R1PRO_SIM_GRIPPER_COMMAND_RATE_HZ
export R1PRO_SIM_GRIPPER_COMMAND_TIMEOUT_SEC
export R1PRO_BODY_GATE_WINDOW_SEC R1PRO_BODY_GATE_ACTIVATION_M
export R1PRO_BODY_GATE_ENTER_RATIO R1PRO_BODY_GATE_LATERAL_ENTER_RATIO
export R1PRO_BODY_GATE_HOLD_RATIO
export R1PRO_BODY_GATE_RELEASE_M
export R1PRO_BODY_HORIZONTAL_GATE_ENABLED
export R1PRO_SHARED_USD="$R1PRO_MODEL_ROOT/$R1PRO_SHARED_USD_REL"
export R1PRO_BODY_WORKSPACE_CONFIG="$R1PRO_WBC_BASELINE/config/omni_mobile_humble.info"
export R1PRO_BASE_POSE_UDP_PORT=49155
mkdir -p "$ROOT/cache" "$ROOT/logs"
exec 9>"$ROOT/cache/isaac_vr.lock"
flock -n 9 || { echo "[ERROR] VR Isaac runtime is already running" >&2; exit 1; }

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1090
source "$GALAXEA_ROS_OVERLAY"
export ROS_LOG_DIR="$ROOT/logs"
ROS_DOMAIN_ID="$R1PRO_VR_ROS_DOMAIN_ID" ROS_LOCALHOST_ONLY=0 \
  python3 "$ROOT/scripts/vr_pose_udp_ingress.py" & INGRESS_PID=$!
ROS_DOMAIN_ID="$ROS_DOMAIN_ID" ROS_LOCALHOST_ONLY=1 \
  python3 "$R1PRO_WBC_BASELINE/scripts/base_pose_ros_bridge.py" & BASE_PID=$!
ROS_DOMAIN_ID="$ROS_DOMAIN_ID" ROS_LOCALHOST_ONLY=1 \
  python3 "$ROOT/scripts/vr_pose_to_isaac_targets.py" & VR_PID=$!
ROS_DOMAIN_ID="$ROS_DOMAIN_ID" ROS_LOCALHOST_ONLY=1 \
  python3 "$ROOT/scripts/sim_gripper_adapter.py" & GRIPPER_PID=$!
ISAAC_PID=""
cleanup() {
  [[ -z "$ISAAC_PID" ]] || kill "$ISAAC_PID" 2>/dev/null || true
  kill "$GRIPPER_PID" "$VR_PID" "$BASE_PID" "$INGRESS_PID" 2>/dev/null || true
  wait "$GRIPPER_PID" "$VR_PID" "$BASE_PID" "$INGRESS_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

sleep 0.5
kill -0 "$VR_PID" 2>/dev/null || { echo "[ERROR] VR bridge failed to start" >&2; exit 1; }
kill -0 "$INGRESS_PID" 2>/dev/null || { echo "[ERROR] /vr_pose ingress failed to start" >&2; exit 1; }
kill -0 "$GRIPPER_PID" 2>/dev/null || { echo "[ERROR] simulation gripper adapter failed to start" >&2; exit 1; }

ISAAC_PREFIX="$(cd "$(dirname "$ISAAC_PYTHON")/.." && pwd)"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:$ISAAC_PREFIX/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble/lib"
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
echo "[INFO] VR mapping: left/right controllers -> hand targets; HMD -> BodyTarget"
echo "[INFO] VR DDS domain: $R1PRO_VR_ROS_DOMAIN_ID; simulation DDS domain: $ROS_DOMAIN_ID (localhost only)"
echo "[INFO] Move naturally after all three 'Captured ... anchor' messages appear"
"$ISAAC_PYTHON" "$ROOT/scripts/isaac_vr_runtime.py" & ISAAC_PID=$!
wait "$ISAAC_PID"
