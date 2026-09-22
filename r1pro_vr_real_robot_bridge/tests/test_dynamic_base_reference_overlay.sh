#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PKG="$ROOT/ocs2_real_overlay/src/ocs2_mobile_manipulator"
CTRL="$ROOT/ocs2_real_overlay/src/ocs2_arm_controller"

test -f "$PKG/include/ocs2_mobile_manipulator/cost/DynamicBaseReferenceCost.h"
test -f "$PKG/src/cost/DynamicBaseReferenceCost.cpp"
test -f "$PKG/test/testDynamicBaseReferenceCost.cpp"

grep -Fq 'DynamicBaseReferenceCost.cpp' "$PKG/CMakeLists.txt"
grep -Fq 'testDynamicBaseReferenceCost.cpp' "$PKG/CMakeLists.txt"
grep -Fq 'dynamicBaseReference' "$PKG/src/MobileManipulatorInterface.cpp"
grep -Fq 'getDynamicBaseReference' "$PKG/include/ocs2_mobile_manipulator/MobileManipulatorInterface.h"

# The controller must feed target intent before solving and measured odometry
# into the same real-only dynamic reference object.
grep -Fq 'updateBodyTargetIntent' "$CTRL/src/control/CtrlComponent.cpp"
grep -Fq 'updateMeasuredBase' "$CTRL/src/control/CtrlComponent.cpp"

# Runtime ownership remains inside this module and both overlay packages are mandatory.
grep -Fq 'ocs2_mobile_manipulator' "$ROOT/scripts/build_ocs2_real_overlay.sh"
grep -Fq 'baseReference' "$ROOT/scripts/start_ocs2.sh"
if rg -q 'intentEnterRatio|intentHoldRatio|BASE_REFERENCE_(ENTER|HOLD)_RATIO' \
    "$PKG" "$ROOT/config/real_robot.env" "$ROOT/scripts/start_ocs2.sh"; then
  echo "dynamic base reference still duplicates the upstream X/Y ratio gate" >&2
  exit 1
fi

echo "dynamic base-reference overlay wiring tests OK"
