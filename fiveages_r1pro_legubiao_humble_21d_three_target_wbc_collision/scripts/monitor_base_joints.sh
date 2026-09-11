#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/source_env.sh"
set -u

exec python3 "$ROOT/scripts/monitor_base_joints.py" "$@"

