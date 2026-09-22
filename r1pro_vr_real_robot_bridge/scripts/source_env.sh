#!/usr/bin/env bash
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# ROS/ament setup hooks read optional variables without ${var:-} guards and
# therefore must be sourced with nounset disabled. Preserve the caller's mode.
case $- in
  *u*) R1PRO_RESTORE_NOUNSET=true ;;
  *) R1PRO_RESTORE_NOUNSET=false ;;
esac
set +u
source "$ROOT/config/real_robot.env"
source /opt/ros/humble/setup.bash
if [[ ! -f "$R1PRO_VR_ROS_OVERLAY" ]]; then
  echo "[ERROR] Missing VR message overlay: $R1PRO_VR_ROS_OVERLAY" >&2
  return 1 2>/dev/null || exit 1
fi
source "$R1PRO_VR_ROS_OVERLAY"
if [[ -f "$ROOT/cache/vendor_interfaces/install/setup.bash" ]]; then
  source "$ROOT/cache/vendor_interfaces/install/setup.bash"
fi
source "$R1PRO_WBC_ROOT/../fiveages_r1pro_legubiao_humble_18d_dual_target_wbc/ros_ws/install/setup.bash"
source "$R1PRO_WBC_ROOT/ros_ws/install/setup.bash"
export R1PRO_OCS2_REAL_OVERLAY_INSTALL="$ROOT/cache/ocs2_real_overlay/install"
if [[ -f "$R1PRO_OCS2_REAL_OVERLAY_INSTALL/setup.bash" ]]; then
  source "$R1PRO_OCS2_REAL_OVERLAY_INSTALL/setup.bash"
fi
export R1PRO_MOBILE_ROOT="$R1PRO_WBC_ROOT"
export R1PRO_MODEL_ROOT="$R1PRO_WBC_ROOT"
export R1PRO_BASELINE_ROOT="$R1PRO_WBC_ROOT/../fiveages_r1pro_legubiao_humble_18d_dual_target_wbc"
export PYTHONPATH="$ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_LOG_DIR="$ROOT/logs/ros"
mkdir -p "$ROOT/cache/locks" "$ROOT/cache/runtime" "$ROS_LOG_DIR"
if [[ "$R1PRO_RESTORE_NOUNSET" == true ]]; then
  set -u
fi
unset R1PRO_RESTORE_NOUNSET
