#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/config/real_robot.env"
CANON="$R1PRO_WBC_ROOT"
START="$ROOT/scripts/start_ocs2.sh"

test -f "$CANON/ros_ws/src/ocs2_mobile_manipulator/src/cost/DynamicBaseReferenceCost.cpp"
test -f "$CANON/ros_ws/src/ocs2_arm_controller/src/control/CtrlComponent.cpp"
grep -Fq 'EXPECTED_ARM_PREFIX="$R1PRO_WBC_ROOT/ros_ws/install/ocs2_arm_controller"' "$START"
grep -Fq 'EXPECTED_MOBILE_PREFIX="$R1PRO_WBC_ROOT/ros_ws/install/ocs2_mobile_manipulator"' "$START"
grep -Fq 'Using canonical FiveAges OCS2 source' "$START"
grep -Fq 'base_odom_topic: /r1pro/real/odom' "$START"
if grep -Eq 'R1PRO_OCS2_REAL_OVERLAY|build_ocs2_real_overlay|cat >>.*TASK' "$ROOT/scripts/source_env.sh" "$START"; then
  echo "private real OCS2 overlay wiring remains" >&2
  exit 1
fi
test ! -e "$ROOT/ocs2_real_overlay/src"
echo "real bridge canonical OCS2 source wiring OK"
