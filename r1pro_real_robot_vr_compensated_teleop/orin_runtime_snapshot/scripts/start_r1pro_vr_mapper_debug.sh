#!/usr/bin/env bash
set -eo pipefail

# DEBUG-ONLY mapper launcher.
# No robot command topics are published by r1pro_vr_mapper.py.

source ~/galaxea/install/setup.bash

SCRIPT_DIR="$HOME/r1pro_vr_teleop/vr_input"

python3 "$SCRIPT_DIR/r1pro_vr_mapper.py" \
  --ros-args \
  -p vr_pose_topic:=/vr_pose \
  -p stale_timeout_s:=0.25 \
  -p zero_position_norm_threshold_m:=0.0001 \
  -p require_both_controllers:=true \
  -p tracking_loss_grace_s:=0.25 \
  -p publish_rate_hz:=60.0
