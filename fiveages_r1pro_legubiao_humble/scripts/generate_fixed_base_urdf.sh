#!/usr/bin/env bash
set -eo pipefail

experiment_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "${experiment_root}/ros_ws/install/setup.bash"
set -u

xacro \
  "${experiment_root}/vendor/robot_descriptions/humanoid/Galaxea/galaxea_r1pro_description/xacro/robot.xacro" \
  enable_wheel_joints:=false \
  -o "${experiment_root}/config/fiveages_r1pro_fixed_base.urdf"

check_urdf "${experiment_root}/config/fiveages_r1pro_fixed_base.urdf"
