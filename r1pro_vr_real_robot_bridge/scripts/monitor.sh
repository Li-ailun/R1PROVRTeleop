#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/source_env.sh"
source "$ROOT/scripts/real_mode.sh"
if (( $# == 0 )) && ! flock -n "$ROOT/cache/locks/real_bridge.lock" true &&
    [[ "$(<"$ROOT/cache/locks/real_bridge.lock")" == 18D ]]; then
  set -- --fixed-base
fi
real_mode "$@"
exec python3 -m r1pro_real_bridge.monitor --ros-args -p fixed_base:="$FIXED_BASE"

