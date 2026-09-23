#!/usr/bin/env bash
set -Eeuo pipefail

if [[ $# -ne 4 ]]; then
  echo "usage: $0 SOURCE DESTINATION RECOMPILE_LIBRARIES DYNAMIC_BASE_REFERENCE_ENABLED" >&2
  exit 2
fi

SOURCE="$1"
DESTINATION="$2"
RECOMPILE_LIBRARIES="$3"
DYNAMIC_BASE_REFERENCE_ENABLED="$4"

for value in "$RECOMPILE_LIBRARIES" "$DYNAMIC_BASE_REFERENCE_ENABLED"; do
  if [[ "$value" != true && "$value" != false ]]; then
    echo "[ERROR] Expected true or false, got: $value" >&2
    exit 2
  fi
done

sed -E \
  -e "s/^([[:space:]]*recompileLibraries[[:space:]]+)(true|false)/\1$RECOMPILE_LIBRARIES/" \
  -e "/^baseReference[[:space:]]*$/,/^[[:space:]]*}/ s/^([[:space:]]*activate[[:space:]]+)(true|false)/\1$DYNAMIC_BASE_REFERENCE_ENABLED/" \
  "$SOURCE" >"$DESTINATION"
