#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

grep -Fq 'R1PRO_REAL_BODY_GATE_WINDOW_SEC:=0.30' "$ROOT/config/real_robot.env"
grep -Fq 'R1PRO_REAL_BODY_GATE_ACTIVATION_M:=0.005' "$ROOT/config/real_robot.env"
grep -Fq 'R1PRO_REAL_BODY_GATE_ENTER_RATIO:=1.8' "$ROOT/config/real_robot.env"
grep -Fq 'R1PRO_REAL_BODY_GATE_LATERAL_ENTER_RATIO:=0.8' "$ROOT/config/real_robot.env"
grep -Fq 'R1PRO_REAL_BODY_GATE_HOLD_RATIO:=0.8' "$ROOT/config/real_robot.env"
grep -Fq 'R1PRO_REAL_BODY_GATE_RELEASE_M:=0.002' "$ROOT/config/real_robot.env"
grep -Fq 'body_gate_lateral_enter_ratio:=' "$ROOT/scripts/start_real_bridge.sh"
grep -Fq 'declare_parameter("body_gate_lateral_enter_ratio", 0.8)' \
  "$ROOT/src/r1pro_real_bridge/vr_target_bridge.py"

echo "Real asymmetric body gate defaults and startup wiring OK"
