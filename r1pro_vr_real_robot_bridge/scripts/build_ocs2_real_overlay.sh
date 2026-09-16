#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/source_env.sh"

WORK="$ROOT/cache/ocs2_real_overlay"
SOURCE="$ROOT/ocs2_real_overlay/src"

echo "[INFO] Building module-owned OCS2 real overlay"
echo "[INFO] Source:  $SOURCE/ocs2_arm_controller"
echo "[INFO] Install: $WORK/install"

colcon --log-base "$WORK/log" build \
  --base-paths "$SOURCE" \
  --packages-select ocs2_arm_controller \
  --build-base "$WORK/build" \
  --install-base "$WORK/install" \
  --merge-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

test -s "$WORK/install/lib/ocs2_arm_controller/libocs2_arm_controller.so"
echo "[PASS] OCS2 real overlay built: $WORK/install"
