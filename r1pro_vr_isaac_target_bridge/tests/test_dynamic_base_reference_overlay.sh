#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MOBILE="$ROOT/ocs2_sim_overlay/src/ocs2_mobile_manipulator"
CTRL="$ROOT/ocs2_sim_overlay/src/ocs2_arm_controller"

test -f "$MOBILE/include/ocs2_mobile_manipulator/cost/DynamicBaseReferenceCost.h"
test -f "$MOBILE/src/cost/DynamicBaseReferenceCost.cpp"
test -f "$MOBILE/test/testDynamicBaseReferenceCost.cpp"
grep -Fq 'updateBodyTargetIntent' "$CTRL/src/control/CtrlComponent.cpp"
grep -Fq 'updateMeasuredBase' "$CTRL/src/control/CtrlComponent.cpp"
grep -Fq 'ocs2_mobile_manipulator ocs2_arm_controller' "$ROOT/scripts/build_ocs2_sim_overlay.sh"
grep -Fq 'R1PRO_OCS2_SIM_OVERLAY_INSTALL' "$ROOT/scripts/start_ocs2_sim_overlay.sh"
grep -Fq 'start_ocs2_sim_overlay.sh' "$ROOT/scripts/start_ocs2.sh"

echo "Isaac dynamic base-reference overlay wiring tests OK"
