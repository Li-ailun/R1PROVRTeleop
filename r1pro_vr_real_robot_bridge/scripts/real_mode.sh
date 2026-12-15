#!/usr/bin/env bash
# Shared by both launchers. Each process keeps its original per-role lock on fd 9.
real_mode() {
  if (( $# == 0 )); then
    FIXED_BASE=false
    DIMENSION=21D
  elif (( $# == 1 )) && [[ "$1" == --fixed-base ]]; then
    FIXED_BASE=true
    DIMENSION=18D
  else
    echo "[ERROR] Expected no arguments or --fixed-base." >&2
    return 2
  fi
}

lock_real_mode() {
  local dir="$1" role="$2" peer=real_bridge
  [[ "$role" == real_bridge ]] && peer=ocs2
  # Serialize registration. An old marker only counts while its lock is held.
  exec 8>>"$dir/mode.lock"
  flock 8
  exec 9>>"$dir/$role.lock"
  if ! flock -n 9; then
    echo "[ERROR] Real $role is already running." >&2
    exec 8>&- 9>&-
    return 1
  fi
  if ! flock -n "$dir/$peer.lock" true && [[ "$(<"$dir/$peer.lock")" != "$DIMENSION" ]]; then
    echo "[ERROR] Cannot use $DIMENSION with the running $peer. Start a matching pair." >&2
    exec 8>&- 9>&-
    return 1
  fi
  printf '%s\n' "$DIMENSION" >"$dir/$role.lock"
  exec 8>&-
}
