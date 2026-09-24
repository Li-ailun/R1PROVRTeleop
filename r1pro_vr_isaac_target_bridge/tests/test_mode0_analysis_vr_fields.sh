#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

grep -Fq '"x_vel": float(msg.x_vel)' "$ROOT/scripts/vr_pose_udp_ingress.py"
grep -Fq '"y_vel": float(msg.y_vel)' "$ROOT/scripts/vr_pose_udp_ingress.py"
grep -Fq '"angular_vel": float(msg.angular_vel)' "$ROOT/scripts/vr_pose_udp_ingress.py"
grep -Fq '"vr_x_vel"' "$ROOT/scripts/mode0_analysis_recorder.py"
grep -Fq '"vr_y_vel"' "$ROOT/scripts/mode0_analysis_recorder.py"
grep -Fq '"vr_angular_vel"' "$ROOT/scripts/mode0_analysis_recorder.py"

echo "Simulation mode-0 VR analysis fields OK"
