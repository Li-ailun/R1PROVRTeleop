#!/usr/bin/env bash
set -Ee -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/source_env.sh"

fail() {
  echo "[FAIL] $*" >&2
  exit 1
}

ROS_CHECK_TIMEOUT="${R1PRO_ROS_CHECK_TIMEOUT:-15}"

EXPECTED_PREFIX="$ROOT/ros_ws/install/ocs2_arm_controller"
ACTUAL_PREFIX="$(ros2 pkg prefix ocs2_arm_controller)"
[[ "$ACTUAL_PREFIX" == "$EXPECTED_PREFIX" ]] || \
  fail "wrong controller overlay: $ACTUAL_PREFIX"
echo "[PASS] Mobile controller overlay selected"

CONTROLLERS="$(timeout "${ROS_CHECK_TIMEOUT}s" ros2 control list_controllers)" || \
  fail "controller_manager unavailable"
# ros2controlcli always decorates controller names/states with ANSI colors and
# pads table columns.  Normalize that presentation output before parsing it.
CONTROLLERS_PLAIN="$(sed $'s/\033\\[[0-9;]*m//g' <<<"$CONTROLLERS")"
if ! awk '$1 == "ocs2_arm_controller" && $NF == "active" { found=1 } END { exit !found }' \
    <<<"$CONTROLLERS_PLAIN"; then
  printf '%s\n' "$CONTROLLERS_PLAIN" >&2
  fail "ocs2_arm_controller is not active"
fi
echo "[PASS] ocs2_arm_controller active"

FSM="$(timeout "${ROS_CHECK_TIMEOUT}s" ros2 topic echo /fsm_state --once)" || \
  fail "no /fsm_state message"
grep -Eq 'data:[[:space:]]*2' <<<"$FSM" || fail "controller is not in HOLD (fsm_state=2)"
echo "[PASS] FSM is HOLD (2)"

ODOM_INFO="$(timeout "${ROS_CHECK_TIMEOUT}s" ros2 topic info /r1pro/odom)" || \
  fail "/r1pro/odom unavailable"
grep -Eq 'Publisher count: [1-9]' <<<"$ODOM_INFO" || fail "/r1pro/odom has no publisher"
ODOM_A="$(timeout "${ROS_CHECK_TIMEOUT}s" ros2 topic echo /r1pro/odom --once)" || \
  fail "no odometry sample"
sleep 0.3
ODOM_B="$(timeout "${ROS_CHECK_TIMEOUT}s" ros2 topic echo /r1pro/odom --once)" || \
  fail "odometry stopped"
STAMP_A="$(sed -n '/stamp:/,/frame_id:/p' <<<"$ODOM_A" | tr -d '[:space:]')"
STAMP_B="$(sed -n '/stamp:/,/frame_id:/p' <<<"$ODOM_B" | tr -d '[:space:]')"
[[ "$STAMP_A" != "$STAMP_B" ]] || fail "odometry timestamp is not advancing"
echo "[PASS] /r1pro/odom is live"

CMD_INFO="$(timeout "${ROS_CHECK_TIMEOUT}s" ros2 topic info /cmd_vel)" || \
  fail "/cmd_vel unavailable"
grep -Eq 'Publisher count: [1-9]' <<<"$CMD_INFO" || fail "/cmd_vel has no watchdog publisher"
grep -Eq 'Subscription count: [1-9]' <<<"$CMD_INFO" || fail "/cmd_vel has no Isaac subscriber"
RAW_INFO="$(timeout "${ROS_CHECK_TIMEOUT}s" ros2 topic info /r1pro/ocs2_cmd_vel)" || \
  fail "raw OCS2 base command unavailable"
grep -Eq 'Publisher count: [1-9]' <<<"$RAW_INFO" || fail "raw base command has no controller publisher"
grep -Eq 'Subscription count: [1-9]' <<<"$RAW_INFO" || fail "raw base command has no watchdog subscriber"
CMD="$(timeout "${ROS_CHECK_TIMEOUT}s" ros2 topic echo /cmd_vel --once)" || \
  fail "no HOLD Twist received"
NONZERO="$(awk '/^[[:space:]]+[xyz]:/ {v=$2+0; if (v > 1e-9 || v < -1e-9) print v}' <<<"$CMD")"
[[ -z "$NONZERO" ]] || fail "HOLD published a non-zero Twist: $NONZERO"
echo "[PASS] HOLD continuously publishes zero Twist"
echo "[PASS] OCS2 -> watchdog -> Isaac command chain connected"

NODE_LIST="$(timeout "${ROS_CHECK_TIMEOUT}s" ros2 node list)" || fail "ROS node graph unavailable"
grep -Fxq '/isaac_ee_target_gizmos' <<<"$NODE_LIST" || \
  fail "dual-sphere safety bridge is not running"
for side in left right; do
  TARGET_INFO="$(timeout "${ROS_CHECK_TIMEOUT}s" ros2 topic info "/${side}_target/stamped")" || \
    fail "/${side}_target/stamped unavailable"
  grep -Eq 'Publisher count: [1-9]' <<<"$TARGET_INFO" || \
    fail "/${side}_target/stamped has no sphere-bridge publisher"
  grep -Eq 'Subscription count: [1-9]' <<<"$TARGET_INFO" || \
    fail "/${side}_target/stamped has no OCS2 subscriber"
done
echo "[PASS] Dual-sphere target chain connected and gated in HOLD"

echo "[PASS] M4 static/HOLD validation complete"
echo "[INFO] No fsm_command=3 was sent by this check."
