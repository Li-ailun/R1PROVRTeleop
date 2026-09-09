#!/usr/bin/env bash
set -Ee -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/source_env.sh"
exec python3 "$ROOT/scripts/test_real_sphere_smoke.py"
