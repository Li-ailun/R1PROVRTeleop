#!/usr/bin/env bash
set -eo pipefail
source "$HOME/galaxea/install/setup.bash"
set -u

exec python3 "$HOME/r1pro_vr_teleop/vr_input/r1pro_relaxedik_command_bridge.py" \
  --ros-args \
  -p command_left:=true \
  -p command_right:=true \
  -p publish_rate_hz:=30.0 \
  -p robot_pose_stale_timeout_s:=0.50 \
  -p mapper_state_stale_timeout_s:=0.35 \
  -p delta_stale_timeout_s:=0.30 \
  -p arm_translation_tolerance_m:=0.100 \
  -p arm_rotation_tolerance_deg:=30.0 \
  -p command_deadband_translation_m:=0.003 \
  -p command_deadband_rotation_deg:=1.0 \
  -p max_translation_radius_m:=0.300 \
  -p trip_translation_radius_m:=0.400 \
  -p max_rotation_deg:=90.0 \
  -p trip_rotation_deg:=120.0 \
  -p max_linear_speed_mps:=0.080 \
  -p max_angular_speed_deg_s:=45.0 \
  -p tracking_error_trip_m:=0.100 \
  -p tracking_error_trip_deg:=45.0 \
  -p torso_translation_drift_trip_m:=0.010 \
  -p torso_rotation_drift_trip_deg:=1.0 \
  -p block_if_debug_bridge_present:=true
