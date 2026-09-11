#!/usr/bin/env bash
set -Ee -o pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/bridge.env"
exec "$R1PRO_WBC_BASELINE/scripts/monitor_21d_sphere_test.sh"

