#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

grep -Fq 'BLOCKAGE_PROTECTION' "$ROOT/src/r1pro_real_bridge/command_adapter.py"
grep -Fq 'HardwareBlockageLatch' "$ROOT/src/r1pro_real_bridge/command_adapter.py"
grep -Fq '/hdas/feedback_status_' "$ROOT/src/r1pro_real_bridge/command_adapter.py"
grep -Fq 'request_safety_stop' "$ROOT/src/r1pro_real_bridge/command_adapter.py"
grep -Fq '/r1pro/real/safety/stop_request' \
  "$ROOT/src/r1pro_real_bridge/command_adapter.py"
grep -Fq '/r1pro/real/ocs2_emergency_stop' "$ROOT/src/r1pro_real_bridge/command_adapter.py"
grep -Fq 'r1pro_real_bridge.ocs2_emergency_stop' "$ROOT/scripts/start_ocs2.sh"
grep -Fq 'kill -KILL -- "-$LAUNCH_PID"' "$ROOT/scripts/start_ocs2.sh"
grep -Fq 'build_vendor_interfaces.sh' "$ROOT/README.md"
grep -Fq 'cache/vendor_interfaces/install/setup.bash' "$ROOT/scripts/source_env.sh"
test -f "$ROOT/vendor_interfaces/src/hdas_msg/msg/FeedbackStatus.msg"
test -f "$ROOT/vendor_interfaces/src/hdas_msg/msg/FeedbackStatusDetail.msg"

echo "Hardware blockage safety wiring OK"
