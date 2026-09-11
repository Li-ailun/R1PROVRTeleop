#!/usr/bin/env python3
"""Run the frozen Isaac runtime while overriding only its target-gizmo module."""

import os
import runpy
import sys
from pathlib import Path


HERE = Path(__file__).resolve().parent
BASELINE = Path(os.environ["R1PRO_WBC_BASELINE"])
RUNTIME = BASELINE / "scripts/isaac_mobile_base_runtime.py"
sys.path.insert(0, str(HERE))
runpy.run_path(str(RUNTIME), run_name="__main__")

