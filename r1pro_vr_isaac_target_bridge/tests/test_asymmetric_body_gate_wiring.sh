#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

grep -Fq 'R1PRO_BODY_GATE_WINDOW_SEC:=0.30' "$ROOT/config/bridge.env"
grep -Fq 'R1PRO_BODY_GATE_ACTIVATION_M:=0.005' "$ROOT/config/bridge.env"
grep -Fq 'R1PRO_BODY_GATE_ENTER_RATIO:=1.8' "$ROOT/config/bridge.env"
grep -Fq 'R1PRO_BODY_GATE_LATERAL_ENTER_RATIO:=0.8' "$ROOT/config/bridge.env"
grep -Fq 'R1PRO_BODY_GATE_HOLD_RATIO:=0.8' "$ROOT/config/bridge.env"
grep -Fq 'R1PRO_BODY_GATE_RELEASE_M:=0.002' "$ROOT/config/bridge.env"
grep -Eq '^export .*R1PRO_BODY_GATE_LATERAL_ENTER_RATIO' \
  "$ROOT/scripts/start_isaac_vr_targets.sh"

echo "Asymmetric body gate defaults and startup wiring OK"
