#!/usr/bin/env bash
set -eo pipefail

experiment_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
set -u
cd "${experiment_root}/ros_ws"

colcon build \
  --symlink-install \
  --packages-up-to \
    galaxea_r1pro_description \
    topic_based_ros2_control \
    ocs2_arm_controller \
    arms_target_manager \
  --event-handlers console_cohesion+ \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
