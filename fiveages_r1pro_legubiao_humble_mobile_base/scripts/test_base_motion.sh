#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-}"
DURATION="${2:-2.0}"

# shellcheck disable=SC1091
source "$ROOT/scripts/source_env.sh"
set -u

case "$MODE" in
  forward)  COMMAND=(--vx  0.15 --vy  0.00 --omega  0.00) ;;
  backward) COMMAND=(--vx -0.15 --vy  0.00 --omega  0.00) ;;
  left)     COMMAND=(--vx  0.00 --vy  0.15 --omega  0.00) ;;
  right)    COMMAND=(--vx  0.00 --vy -0.15 --omega  0.00) ;;
  ccw)      COMMAND=(--vx  0.00 --vy  0.00 --omega  0.25) ;;
  cw)       COMMAND=(--vx  0.00 --vy  0.00 --omega -0.25) ;;
  stop)     COMMAND=(--vx  0.00 --vy  0.00 --omega  0.00) ; DURATION=1.0 ;;
  *)
    echo "Usage: $0 {forward|backward|left|right|ccw|cw|stop} [duration_seconds]" >&2
    exit 2
    ;;
esac

exec python3 "$ROOT/scripts/publish_base_test.py" "${COMMAND[@]}" --duration "$DURATION"

