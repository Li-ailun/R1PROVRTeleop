#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOURCE="$ROOT/ocs2_real_overlay/src/ocs2_arm_controller/src/control/CtrlComponent.cpp"
HEADER="$ROOT/ocs2_real_overlay/src/ocs2_arm_controller/include/ocs2_arm_controller/control/CtrlComponent.h"

test -f "$SOURCE"
grep -Fq 'const int64_t check_ns = node_->now().nanoseconds();' "$SOURCE"
grep -Fq 'check_ns - arrival_ns' "$SOURCE"
if grep -Fq 'time.nanoseconds() - arrival_ns' "$SOURCE"; then
  echo "overlay still compares callback arrival against an earlier controller-cycle timestamp" >&2
  exit 1
fi

# /body_current_pose must have exactly one producer inside the controller.
# The shared visualizer already owns that publisher, so configure its body
# frame and do not create a second publisher in CtrlComponent.
grep -Fq 'viz_cfg.body_frame = "torso_link4";' "$HEADER"
if grep -Fq 'body_current_pose_publisher_' "$SOURCE" "$HEADER"; then
  echo "overlay still contains the duplicate CtrlComponent body pose publisher" >&2
  exit 1
fi

# A fresh real-robot OCS2 session must capture the elbow direction from the
# same measured/HOLD state used for the posture nominal.
if [[ "$(grep -Fc 'interface_->captureElbowDirectionReference(observation_.state, observation_.time);' "$SOURCE")" -ne 1 ]]; then
  echo "overlay resetMpc does not capture exactly one elbow entry reference" >&2
  exit 1
fi
grep -Fq 'posture nominal and elbow entry reference' "$SOURCE"

echo "OCS2 real overlay freshness and single body-pose publisher tests OK"
