#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RENDER="$ROOT/scripts/render_mobile_task.sh"
SOURCE="$ROOT/config/omni_mobile_humble.info"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

test -x "$RENDER"

"$RENDER" "$SOURCE" "$TMP_DIR/enabled.info" false true
"$RENDER" "$SOURCE" "$TMP_DIR/disabled.info" true false

python3 - "$TMP_DIR/enabled.info" "$TMP_DIR/disabled.info" <<'PY'
from pathlib import Path
import re
import sys

def base_activate(path: str) -> str:
    text = Path(path).read_text()
    block = text[text.index("baseReference\n{"):]
    match = re.search(r"(?m)^\s*activate\s+(true|false)\s*$", block)
    assert match, path
    return match.group(1)

assert base_activate(sys.argv[1]) == "true"
assert base_activate(sys.argv[2]) == "false"
assert re.search(r"(?m)^\s*recompileLibraries\s+false\s*$", Path(sys.argv[1]).read_text())
assert re.search(r"(?m)^\s*recompileLibraries\s+true\s*$", Path(sys.argv[2]).read_text())
PY

if "$RENDER" "$SOURCE" "$TMP_DIR/invalid.info" false maybe 2>/dev/null; then
  echo "invalid base-reference flag was accepted" >&2
  exit 1
fi

REAL="$ROOT/../r1pro_vr_real_robot_bridge/scripts/start_ocs2.sh"
SIM="$ROOT/../r1pro_vr_isaac_target_bridge/scripts/start_ocs2_canonical.sh"
for launcher in "$REAL" "$SIM"; do
  grep -Fq 'R1PRO_DYNAMIC_BASE_REFERENCE_ENABLED:-true' "$launcher"
  grep -Fq 'render_mobile_task.sh' "$launcher"
done

echo "dynamic base-reference runtime switch tests OK"
