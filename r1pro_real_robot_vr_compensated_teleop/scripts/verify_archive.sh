#!/usr/bin/env bash
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FAIL=0

check_file()
{
    if [ -f "$ROOT/$1" ]; then
        echo "[PASS] $1"
    else
        echo "[FAIL] $1"
        FAIL=1
    fi
}

check_dir()
{
    if [ -d "$ROOT/$1" ]; then
        echo "[PASS] $1/"
    else
        echo "[FAIL] $1/"
        FAIL=1
    fi
}

echo "===== REQUIRED FILES ====="

check_file "README.md"
check_file "ARCHIVE_STATUS.md"
check_file "runtime/r1pro_whole_body_mode_selector.py"
check_file "runtime/torso/r1pro_torso_resume_offset_bridge.py"
check_file "tools/plot_torso_continuity.py"
check_file "docs/REAL_ROBOT_USAGE.md"
check_file "docs/IMPLEMENTATION.md"
check_file "provenance/SOURCE.txt"

echo
echo "===== REQUIRED DIRECTORIES ====="

check_dir "sessions/R1PROVRTeleop_whole_body_selector.d"
check_dir "orin_runtime_snapshot"
check_dir "reference_success_versions"

echo
echo "===== CORE LOGIC ====="

grep -q 'target_joint_state_torso_official' \
"$ROOT/runtime/r1pro_whole_body_mode_selector.py" \
&& echo "[PASS] official torso target logic present" \
|| { echo "[FAIL] official torso target logic missing"; FAIL=1; }

grep -q 'feedback_torso' \
"$ROOT/runtime/r1pro_whole_body_mode_selector.py" \
&& echo "[PASS] torso feedback logic present" \
|| { echo "[FAIL] torso feedback logic missing"; FAIL=1; }

grep -q 'hold_seen' \
"$ROOT/runtime/r1pro_whole_body_mode_selector.py" \
&& echo "[PASS] HOLD state logic present" \
|| { echo "[FAIL] HOLD state logic missing"; FAIL=1; }

grep -q 'total_reset_active' \
"$ROOT/runtime/r1pro_whole_body_mode_selector.py" \
&& echo "[PASS] total-reset logic present" \
|| { echo "[FAIL] total-reset logic missing"; FAIL=1; }

echo
echo "===== SNAPSHOT CONSISTENCY ====="

if cmp -s \
"$ROOT/runtime/r1pro_whole_body_mode_selector.py" \
"$ROOT/orin_runtime_snapshot/r1pro_whole_body_mode_selector.py"
then
    echo "[PASS] mode selector matches Orin snapshot"
else
    echo "[WARN] mode selector differs from Orin snapshot"
fi

if cmp -s \
"$ROOT/runtime/torso/r1pro_torso_resume_offset_bridge.py" \
"$ROOT/orin_runtime_snapshot/torso/r1pro_torso_resume_offset_bridge.py"
then
    echo "[PASS] torso bridge matches Orin snapshot"
else
    echo "[WARN] torso bridge differs from Orin snapshot"
fi

echo
echo "===== OFFICIAL REFERENCE ====="

check_file "official_reference/vr_teleoperation_whole_body.launch.py"
check_file "official_reference/R1PROVRTeleop_whole_body.d/hdas.yaml"
check_file "official_reference/R1PROVRTeleop_whole_body.d/mobiman.yaml"
check_file "official_reference/R1PROVRTeleop_whole_body.d/ros2_discover.yaml"
check_file "official_reference/R1PROVRTeleop_whole_body.d/system.yaml"
check_file "official_reference/R1PROVRTeleop_whole_body.d/teleop.yaml"
check_file "official_reference/R1PROVRTeleop_whole_body.d/tools.yaml"

if (
    cd "$ROOT" &&
    sha256sum -c provenance/OFFICIAL_REFERENCE_SHA256SUMS.txt >/dev/null 2>&1
); then
    echo "[PASS] official reference SHA256 verified"
else
    echo "[FAIL] official reference SHA256 mismatch"
    FAIL=1
fi

echo
echo "===== RESULT ====="

if [ "$FAIL" -eq 0 ]; then
    echo "[PASS] archive structure is complete"
    exit 0
else
    echo "[FAIL] archive is incomplete"
    exit 1
fi
