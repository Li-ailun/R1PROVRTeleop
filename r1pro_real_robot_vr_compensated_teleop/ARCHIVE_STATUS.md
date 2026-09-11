# Archive Status

Status:

    FROZEN

Archive date:

    2026-09-11

Feature:

    R1 Pro real-robot VR torso mode-switch compensation

Verified historical behavior:

    mode 0:
        normal whole-body VR teleoperation

    mode 2:
        HOLD

    mode 2 -> mode 0:
        torso resumes continuously from current joint position

Robot-side custom root:

    /home/nvidia/r1pro_vr_teleop/

Official Galaxea files:

    kept unchanged

This directory is intended as a final historical archive.

Do not use it as the active development directory for:

    OCS2 WBC
    self collision
    VR-to-Isaac target bridge
    VLA
    other future control experiments
