#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if grep -q 'arm_ocs2_spheres.py' "$ROOT/scripts/start_ocs2.sh"; then
  echo "start_ocs2.sh still competes with the real bridge for FSM ownership" >&2
  exit 1
fi
grep -q 'FSM transitions are owned by start_real_bridge.sh' \
  "$ROOT/scripts/start_ocs2.sh"
echo "Real bridge has exclusive FSM transition ownership"
