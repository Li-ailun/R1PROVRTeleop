#!/usr/bin/env bash
set -Ee -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/bridge.env"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1090
source "$GALAXEA_ROS_OVERLAY"
set -u

export ROS_DOMAIN_ID="$R1PRO_VR_ROS_DOMAIN_ID"
export ROS_LOCALHOST_ONLY=0

exec python3 "$ROOT/scripts/test_body_horizontal_gate_live.py" "$@"
