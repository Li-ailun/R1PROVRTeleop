#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source "$ROOT/scripts/source_env.sh"

test "${ROS_DISTRO:-}" = "humble"
test -n "${AMENT_PREFIX_PATH:-}"
test "${R1PRO_MAX_JOINT_STEP_DEG:-}" = "8.0"
test "${R1PRO_RESET_TOLERANCE_DEG:-}" = "2.0"
test "${R1PRO_RESET_STABLE_DURATION_SEC:-}" = "0.5"
test "${R1PRO_REAL_MOTION_ENABLED:-}" = "true"
test "${R1PRO_REAL_DRY_RUN:-}" = "false"
test "${R1PRO_RESET_TIMEOUT_SEC:-}" = "30.0"
test "${R1PRO_RESET_MAX_SPEED_DEG_S:-}" = "10.0"
test "${R1PRO_VR_TARGET_READY_DELAY_SEC:-}" = "0.5"
test "${R1PRO_OCS_REARM_SETTLE_SEC:-}" = "0.0"
test "${R1PRO_OCS2_SETTLE_SECONDS:-}" = "2.0"
test "${R1PRO_VR_ROS_OVERLAY:-}" = \
  "/home/lixiang/PROJECT/R1PROVRTeleop/r1pro_ros_ws/install/setup.bash"
case $- in
  *u*) ;;
  *) echo "source_env.sh did not restore nounset" >&2; exit 1 ;;
esac
echo "source_env nounset compatibility OK"
