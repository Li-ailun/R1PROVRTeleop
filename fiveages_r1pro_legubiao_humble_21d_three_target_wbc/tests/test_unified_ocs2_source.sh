#!/usr/bin/env bash
set -Eeuo pipefail

CANON="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT="$(cd "$CANON/.." && pwd)"
REAL="$ROOT/r1pro_vr_real_robot_bridge"
SIM="$ROOT/r1pro_vr_isaac_target_bridge"
MOBILE="$CANON/ros_ws/src/ocs2_mobile_manipulator"
CTRL="$CANON/ros_ws/src/ocs2_arm_controller"
TASK="$CANON/config/omni_mobile_humble.info"
BUILD="$CANON/scripts/build_overlay.sh"

test -f "$MOBILE/include/ocs2_mobile_manipulator/cost/DynamicBaseReferenceCost.h"
test -f "$MOBILE/src/cost/DynamicBaseReferenceCost.cpp"
test -f "$MOBILE/test/testDynamicBaseReferenceCost.cpp"
grep -Fq 'DynamicBaseReferenceCost.cpp' "$MOBILE/CMakeLists.txt"
grep -Fq 'testDynamicBaseReferenceCost.cpp' "$MOBILE/CMakeLists.txt"
grep -Fq 'dynamicBaseReference' "$MOBILE/src/MobileManipulatorInterface.cpp"
grep -Fq 'getDynamicBaseReference' "$MOBILE/include/ocs2_mobile_manipulator/MobileManipulatorInterface.h"
grep -Fq -- '--packages-select' "$BUILD"
grep -Fq 'ocs2_mobile_manipulator' "$BUILD"
grep -Fq 'ocs2_arm_controller' "$BUILD"
if grep -Fq 'Real-only' "$MOBILE/include/ocs2_mobile_manipulator/cost/DynamicBaseReferenceCost.h"; then
  echo "canonical OCS2 source is still described as real-only" >&2
  exit 1
fi

CTRL_CPP="$CTRL/src/control/CtrlComponent.cpp"
CTRL_HPP="$CTRL/include/ocs2_arm_controller/control/CtrlComponent.h"
[[ "$(grep -Fc 'updateBodyTargetIntent' "$CTRL_CPP")" -ge 1 ]]
[[ "$(grep -Fc 'updateMeasuredBase' "$CTRL_CPP")" -eq 1 ]]
[[ "$(grep -Fc 'captureElbowDirectionReference(observation_.state, observation_.time);' "$CTRL_CPP")" -eq 1 ]]
[[ "$(grep -Fc 'reference->initialize(observation_.state.head<3>(), observation_.time);' "$CTRL_CPP")" -eq 1 ]]
grep -Fq 'const int64_t check_ns = node_->now().nanoseconds();' "$CTRL_CPP"
grep -Fq 'check_ns - arrival_ns' "$CTRL_CPP"
if grep -Fq 'time.nanoseconds() - arrival_ns' "$CTRL_CPP"; then
  echo "mixed freshness clocks remain" >&2
  exit 1
fi
grep -Fq 'viz_cfg.body_frame = "torso_link4";' "$CTRL_HPP"
if grep -Fq 'body_current_pose_publisher_' "$CTRL_CPP" "$CTRL_HPP"; then
  echo "duplicate body pose publisher remains" >&2
  exit 1
fi

python3 - "$TASK" <<'PY'
from pathlib import Path
import re
import sys

text = Path(sys.argv[1]).read_text()
assert len(re.findall(r"(?m)^baseReference\s*$", text)) == 1
required = {
    "activate": "true",
    "intentWindowSec": "0.30",
    "intentEnterThreshold": "0.010",
    "intentReleaseThreshold": "0.004",
    "stopLinearVelocity": "0.025",
    "stopAngularVelocity": "0.035",
    "stopSettleTime": "0.30",
}
for key, value in required.items():
    assert re.search(rf"(?m)^\s*{key}\s+{re.escape(value)}\s*$", text), (key, value)
start = text.index("bodyWorkspace\n{")
end = text.index("\n}\n\nselfCollision", start)
workspace = text[start:end]
for value in ("(0,0)  -0.20", "(0,0)   0.20", "(1,0)  -0.25",
              "(1,0)   0.25", "(2,0)   0.45", "(2,0)   1.20"):
    assert value in workspace, value
PY

grep -Fq 'EXPECTED_ARM_PREFIX="$R1PRO_WBC_ROOT/ros_ws/install/ocs2_arm_controller"' "$REAL/scripts/start_ocs2.sh"
grep -Fq 'EXPECTED_MOBILE_PREFIX="$R1PRO_WBC_ROOT/ros_ws/install/ocs2_mobile_manipulator"' "$REAL/scripts/start_ocs2.sh"
grep -Fq 'EXPECTED_ARM_PREFIX="$R1PRO_WBC_BASELINE/ros_ws/install/ocs2_arm_controller"' "$SIM/scripts/start_ocs2_canonical.sh"
grep -Fq 'EXPECTED_MOBILE_PREFIX="$R1PRO_WBC_BASELINE/ros_ws/install/ocs2_mobile_manipulator"' "$SIM/scripts/start_ocs2_canonical.sh"
test ! -e "$REAL/ocs2_real_overlay/src"
test ! -e "$SIM/ocs2_sim_overlay/src"
if rg -q 'build_ocs2_(real|sim)_overlay|cache/ocs2_(real|sim)_overlay/install' \
  "$REAL/scripts" "$SIM/scripts" "$REAL/README.md" "$SIM/README.md"; then
  echo "private OCS2 overlay reference remains" >&2
  exit 1
fi
if rg -q 'stateCostPtr|softConstraintPtr|equalityConstraintPtr|QuadraticInputCost|ElbowDirection|DynamicBaseReferenceCost' \
  "$REAL/src" "$REAL/scripts" "$SIM/scripts"; then
  echo "bridge still owns OCS2 policy implementation" >&2
  exit 1
fi

echo "unified OCS2 source tests OK"
