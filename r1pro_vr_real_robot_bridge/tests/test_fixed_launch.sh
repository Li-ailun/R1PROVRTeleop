#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
for script in start_real_bridge_18d start_ocs2_18d; do
  test -x "$ROOT/scripts/$script.sh"
done
source "$ROOT/scripts/real_mode.sh"
LOCKS="$(mktemp -d)"
trap 'unlink "$LOCKS/real_bridge.lock"; unlink "$LOCKS/ocs2.lock"; unlink "$LOCKS/mode.lock"; rmdir "$LOCKS"' EXIT
(
  real_mode --fixed-base
  test "$FIXED_BASE" = true && test "$DIMENSION" = 18D
  lock_real_mode "$LOCKS" real_bridge
  (
    exec 9>&-
    real_mode
    if lock_real_mode "$LOCKS" ocs2; then echo "Mismatched controller accepted"; exit 1; fi
  )
  (
    exec 9>&-
    real_mode --fixed-base
    lock_real_mode "$LOCKS" ocs2
  )
  (
    exec 9>&-
    if lock_real_mode "$LOCKS" real_bridge; then echo "Duplicate bridge accepted"; exit 1; fi
  )
)
(
  real_mode
  test "$FIXED_BASE" = false && test "$DIMENSION" = 21D
  lock_real_mode "$LOCKS" ocs2
  (
    exec 9>&-
    real_mode --fixed-base
    if lock_real_mode "$LOCKS" real_bridge; then echo "Mismatched bridge accepted"; exit 1; fi
  )
)
echo "Fixed and mobile mode pairing OK"
