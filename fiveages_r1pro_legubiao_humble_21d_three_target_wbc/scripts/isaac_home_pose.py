#!/usr/bin/env python3
"""Fixed upper-body reset pose shared by the Isaac-only reset path."""

import math


TORSO_HOME = (0.47, -1.12, -1.24, 0.0)
ARM_HOME = (0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0)

HOME_BY_JOINT = {
    **{f"torso_joint{i + 1}": value for i, value in enumerate(TORSO_HOME)},
    **{f"left_joint{i + 1}": value for i, value in enumerate(ARM_HOME)},
    **{f"right_joint{i + 1}": value for i, value in enumerate(ARM_HOME)},
}


def home_degrees():
    return {name: math.degrees(value) for name, value in HOME_BY_JOINT.items()}
