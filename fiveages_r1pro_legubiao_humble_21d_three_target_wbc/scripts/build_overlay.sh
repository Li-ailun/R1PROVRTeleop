#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/experiment.env"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ ! -f "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash" ]]; then
  echo "[ERROR] Build the validated baseline first: $R1PRO_BASELINE_ROOT" >&2
  exit 1
fi
# shellcheck disable=SC1090
source "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash"
set -u

if ! find "$ROOT/ros_ws/src" -mindepth 1 -maxdepth 3 -name package.xml -print -quit | grep -q .; then
  echo "[INFO] No overlay ROS package exists yet; nothing to build."
  exit 0
fi

cd "$ROOT/ros_ws"
colcon build \
  --symlink-install \
  --event-handlers console_cohesion+ \
  --packages-select ocs2_mobile_manipulator ocs2_arm_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
