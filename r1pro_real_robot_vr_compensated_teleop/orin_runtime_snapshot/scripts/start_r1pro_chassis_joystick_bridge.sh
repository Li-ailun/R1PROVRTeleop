#!/usr/bin/env bash
set -eo pipefail
source "$HOME/galaxea/install/setup.bash"
exec python3 "$HOME/r1pro_vr_teleop/chassis/r1pro_chassis_joystick_bridge.py" \
  --ros-args \
  -p publish_rate_hz:=30.0 \
  -p stale_timeout_s:=0.30 \
  -p deadzone:=0.05 \
  -p scale_vx:=1.0 \
  -p scale_vy:=1.0 \
  -p scale_wz:=1.0 \
  -p sign_vx:=1.0 \
  -p sign_vy:=1.0 \
  -p sign_wz:=1.0
