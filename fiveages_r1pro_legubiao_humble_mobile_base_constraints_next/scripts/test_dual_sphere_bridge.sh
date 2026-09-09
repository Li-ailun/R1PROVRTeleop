#!/usr/bin/env bash
set -Ee -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=191
export ROS_LOG_DIR="$ROOT/logs/ros_test_sphere"
export R1PRO_TARGET_ISAAC_UDP_PORT=49252
export R1PRO_TARGET_ROS_UDP_PORT=49253
mkdir -p "$ROS_LOG_DIR"
exec python3 "$ROOT/scripts/test_dual_sphere_bridge.py"
