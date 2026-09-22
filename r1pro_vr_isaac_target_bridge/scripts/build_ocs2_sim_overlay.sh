#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/config/bridge.env"
set +u
source /opt/ros/humble/setup.bash
source "$R1PRO_WBC_BASELINE/config/experiment.env"
source "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash"
source "$R1PRO_WBC_BASELINE/ros_ws/install/setup.bash"
set -u

WORK="$ROOT/cache/ocs2_sim_overlay"
SOURCE="$ROOT/ocs2_sim_overlay/src"
echo "[INFO] Building Isaac OCS2 overlay"
colcon --log-base "$WORK/log" build \
  --base-paths "$SOURCE" \
  --packages-select ocs2_mobile_manipulator ocs2_arm_controller \
  --build-base "$WORK/build" \
  --install-base "$WORK/install" \
  --merge-install \
  --cmake-clean-cache \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON

test -s "$WORK/install/lib/libocs2_mobile_manipulator.a"
test -s "$WORK/install/lib/ocs2_arm_controller/libocs2_arm_controller.so"
echo "[PASS] Isaac OCS2 overlay built: $WORK/install"
