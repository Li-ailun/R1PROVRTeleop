#!/usr/bin/env bash

# Galaxea/colcon setup scripts are not guaranteed to be nounset-safe.
set -eo pipefail

source "$HOME/galaxea/install/setup.bash"

# Enable nounset only after the ROS/Galaxea environment has been sourced.
set -u

exec python3 "$HOME/r1pro_vr_teleop/vr_input/r1pro_relaxedik_bridge_debug.py" \
  --ros-args \
  -p robot_pose_stale_timeout_s:=0.50 \
  -p tf_lookup_timeout_s:=0.25
