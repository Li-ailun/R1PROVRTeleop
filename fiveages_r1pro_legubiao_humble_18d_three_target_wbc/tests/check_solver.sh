#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SHARED="${R1PRO_WBC_ROOT:-$ROOT/../fiveages_r1pro_legubiao_humble_21d_three_target_wbc}"
source "$SHARED/scripts/source_env.sh"
set -u
BUILD="$ROOT/cache/solver_check"
cmake -S "$ROOT/tests" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD" -j2
xacro "$(ros2 pkg prefix --share galaxea_r1pro_description)/xacro/robot.xacro" -o "$BUILD/robot.urdf"
python3 "$ROOT/scripts/render_fixed_profile.py" "$SHARED" "$BUILD" --library "$BUILD/fixed"
"$BUILD/check_three_targets" "$BUILD/fixed_base_humble.info" \
    "$SHARED/config/omni_mobile_humble.info" "$BUILD/robot.urdf" "$BUILD"
