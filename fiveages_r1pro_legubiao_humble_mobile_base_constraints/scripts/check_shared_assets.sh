#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/config/experiment.env"

STAGE="$R1PRO_BASELINE_ROOT/$R1PRO_SHARED_USD_REL"
CLOSURE="$R1PRO_BASELINE_ROOT/$R1PRO_USD_CLOSURE_REL"
CONTROLLER_PY="$R1PRO_BASELINE_ROOT/vendor/robot_usds/humanoid/Galaxea_R1/steering_wheel_controller.py"
CONTROLLER_USD="$R1PRO_BASELINE_ROOT/vendor/robot_usds/mobile_base/steering_wheel_controller.usd"

for required in "$R1PRO_BASELINE_ROOT" "$STAGE" "$CLOSURE" "$CONTROLLER_PY" "$CONTROLLER_USD"; do
  if [[ ! -e "$required" ]]; then
    echo "[FAIL] Missing shared baseline asset: $required" >&2
    exit 1
  fi
done

expected=0
missing=0
while IFS= read -r relative_path; do
  [[ -n "$relative_path" ]] || continue
  [[ "$relative_path" != \#* ]] || continue
  expected=$((expected + 1))
  if [[ ! -f "$R1PRO_BASELINE_ROOT/$relative_path" ]]; then
    echo "[FAIL] USD closure member missing: $relative_path" >&2
    missing=$((missing + 1))
  fi
done < "$CLOSURE"

local_usd_count="$(find "$ROOT" -path "$ROOT/cache" -prune -o -type f \
  \( -iname '*.usd' -o -iname '*.usda' -o -iname '*.usdc' -o -iname '*.usdz' \) \
  -print | wc -l)"

echo "[PASS] Shared stage: $STAGE"
echo "[INFO] Stage sha256: $(sha256sum "$STAGE" | awk '{print $1}')"
echo "[INFO] USD closure: expected=$expected missing=$missing"
echo "[INFO] USD files copied into new experiment: $local_usd_count"

if (( expected != 25 )); then
  echo "[FAIL] Expected the validated 25-file USD closure, found $expected entries" >&2
  exit 1
fi
if (( missing != 0 )); then
  exit 1
fi
if (( local_usd_count != 0 )); then
  echo "[FAIL] New experiment must reference, not duplicate, the baseline USD" >&2
  exit 1
fi

echo "[PASS] Shared R1 Pro USD contract is valid"

