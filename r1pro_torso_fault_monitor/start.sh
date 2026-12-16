#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [[ -z "${ROS_DISTRO:-}" ]]; then
  source /opt/ros/humble/setup.bash
fi

# Prefer an already sourced Galaxea installation. The workstation only needs
# the HDAS message overlay, never the VR/OCS2 controller launch environment.
overlay="$PWD/r1pro_vr_real_robot_bridge/cache/vendor_interfaces/install/local_setup.bash"
if ! /usr/bin/python3 -c 'from hdas_msg.msg import FeedbackStatus' 2>/dev/null; then
  if [[ ! -r "$overlay" ]]; then
    echo "Missing hdas_msg. Source the Galaxea SDK or run ./r1pro_vr_real_robot_bridge/scripts/build_vendor_interfaces.sh from the project root." >&2
    exit 1
  fi
  source "$overlay"
fi
exec /usr/bin/python3 -B -m r1pro_torso_fault_monitor "$@"
