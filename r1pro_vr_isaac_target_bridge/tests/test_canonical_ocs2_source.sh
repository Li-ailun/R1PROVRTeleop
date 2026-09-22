#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/config/bridge.env"
START="$ROOT/scripts/start_ocs2_canonical.sh"

test -f "$R1PRO_WBC_BASELINE/ros_ws/src/ocs2_mobile_manipulator/src/cost/DynamicBaseReferenceCost.cpp"
test -f "$R1PRO_WBC_BASELINE/ros_ws/src/ocs2_arm_controller/src/control/CtrlComponent.cpp"
grep -Fq 'EXPECTED_ARM_PREFIX="$R1PRO_WBC_BASELINE/ros_ws/install/ocs2_arm_controller"' "$START"
grep -Fq 'EXPECTED_MOBILE_PREFIX="$R1PRO_WBC_BASELINE/ros_ws/install/ocs2_mobile_manipulator"' "$START"
grep -Fq 'Canonical OCS2:' "$START"
grep -Fq 'Base feedback: /r1pro/odom' "$START"
if grep -Eq 'R1PRO_OCS2_SIM_OVERLAY|build_ocs2_sim_overlay|cat >>.*RUNTIME_TASK' "$START" "$ROOT/scripts/start_ocs2.sh"; then
  echo "private Isaac OCS2 overlay wiring remains" >&2
  exit 1
fi
test ! -e "$ROOT/ocs2_sim_overlay/src"
echo "Isaac bridge canonical OCS2 source wiring OK"
