#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

grep -q 'R1PRO_REAL_BODY_HORIZONTAL_GATE_ENABLED:=true' \
  "$ROOT/config/real_robot.env"
for name in \
  R1PRO_REAL_BODY_HORIZONTAL_GATE_ENABLED \
  R1PRO_REAL_BODY_GATE_WINDOW_SEC \
  R1PRO_REAL_BODY_GATE_ACTIVATION_M \
  R1PRO_REAL_BODY_GATE_ENTER_RATIO \
  R1PRO_REAL_BODY_GATE_HOLD_RATIO \
  R1PRO_REAL_BODY_GATE_RELEASE_M; do
  grep -q -- "\$$name" "$ROOT/scripts/start_real_bridge.sh"
done

grep -q 'body_horizontal_gate_enabled:=' "$ROOT/scripts/start_real_bridge.sh"
grep -q 'body_gate_window_sec:=' "$ROOT/scripts/start_real_bridge.sh"
grep -q 'body_gate_activation_m:=' "$ROOT/scripts/start_real_bridge.sh"
grep -q 'body_gate_enter_ratio:=' "$ROOT/scripts/start_real_bridge.sh"
grep -q 'body_gate_hold_ratio:=' "$ROOT/scripts/start_real_bridge.sh"
grep -q 'body_gate_release_m:=' "$ROOT/scripts/start_real_bridge.sh"

echo "Real BodyTarget gate wiring OK"
