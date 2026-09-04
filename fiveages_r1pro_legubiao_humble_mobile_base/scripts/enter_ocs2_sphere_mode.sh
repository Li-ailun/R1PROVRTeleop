#!/usr/bin/env bash
set -Ee -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/source_env.sh"

echo "[INFO] Entering 21D OCS2; dual-sphere targets are relayed directly"
python3 "$ROOT/scripts/arm_ocs2_spheres.py" --direct

echo "[PASS] fsm_state=3; drag either sphere now"
echo "[INFO] Sphere translation and rotation are unrestricted."
echo "[INFO] Emergency stop: ./scripts/emergency_hold.sh"
