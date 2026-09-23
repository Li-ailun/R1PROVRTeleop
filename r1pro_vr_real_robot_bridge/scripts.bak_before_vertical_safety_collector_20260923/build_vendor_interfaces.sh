#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
set -u
export PYTHONNOUSERSITE=1

cd "$ROOT/vendor_interfaces"
colcon --log-base "$ROOT/cache/vendor_interfaces/log" build \
  --base-paths src \
  --build-base "$ROOT/cache/vendor_interfaces/build" \
  --install-base "$ROOT/cache/vendor_interfaces/install" \
  --packages-select hdas_msg \
  --symlink-install

set +u
source "$ROOT/cache/vendor_interfaces/install/setup.bash"
set -u
python3 -c 'from hdas_msg.msg import FeedbackStatus, MotorTemp; print("[PASS] hdas_msg monitoring interfaces available")'
