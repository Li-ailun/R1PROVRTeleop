#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/experiment.env"

# ROS 2 setup scripts may reference unset variables.
# Temporarily disable nounset while sourcing ROS environments.
set +u
source /opt/ros/humble/setup.bash
source "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash"
source "$ROOT/ros_ws/install/setup.bash"
set -u

export ROS_LOCALHOST_ONLY ROS_DOMAIN_ID

if [[ $# -ne 3 ]]; then
  echo "Usage: $0 X Z PHI" >&2
  echo "Example (small forward bend): $0 0.10 0.65 0.0" >&2
  exit 2
fi

ros2 topic pub --once \
  /ocs2_arm_controller/waist_reference \
  std_msgs/msg/Float64MultiArray \
  "{data: [$1, $2, $3]}"
