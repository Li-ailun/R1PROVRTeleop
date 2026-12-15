#!/usr/bin/env python3
"""Render the 18-joint hardware profile from the two canonical R1 Pro configurations."""

import argparse
from pathlib import Path
import re

import yaml


BASELINE = Path(__file__).resolve().parents[2] / "fiveages_r1pro_legubiao_humble_18d_dual_target_wbc"
MODEL = re.compile(r"^model_information\s*\{.*?^\}", re.MULTILINE | re.DOTALL)


def parameters(profile):
    return profile["control"]["patch"]["ocs2_arm_controller"]["ros__parameters"]


def fixed_task(mobile, fixed, library):
    # Replace only the model description. Keep all three-target costs, bounds,
    # torso guards and the entry elbow reference from the shared controller.
    blocks = MODEL.findall(fixed)
    if len(blocks) != 1 or not re.search(r"^\s*manipulatorModelType\s+0\b", blocks[0], re.M):
        raise ValueError("Expected one fixed-base model (type 0)")
    task, count = MODEL.subn(lambda _: blocks[0], mobile)
    if count != 1:
        raise ValueError("Expected one shared model_information block")
    for key in ("bodyTracking", "bodyWorkspace", "elbowDirection"):
        if not re.search(rf"^{key}\s*\{{\s*activate\s+true\b", task, re.M):
            raise ValueError(f"Expected enabled {key} in shared three-target task")
    ready = all((library / name / "cppad_generated" / f"{name}_lib.so").is_file()
                and (library / name / "cppad_generated" / f"{name}_lib.so").stat().st_size
                for name in ("dynamics_flow_map", "dynamics_jump_map", "dynamics_guard_surfaces"))
    for key, value in ((r"baseReference\s*\{\s*activate", "false"),
                       ("recompileLibraries", "false" if ready else "true")):
        task, count = re.subn(rf"^(\s*{key}\s+)(?:true|false)\b", rf"\g<1>{value}", task, flags=re.M)
        if count != 1:
            raise ValueError(f"Expected one setting for {key}")
    return task


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("shared", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--baseline", type=Path, default=BASELINE)
    parser.add_argument("--library", type=Path)
    args = parser.parse_args()
    shared, baseline = args.shared / "config", args.baseline / "config"
    dest = args.output.resolve()
    library = (args.library or dest / "galaxea_r1pro_fixed_18d").resolve()
    profile = yaml.safe_load((shared / "robot.mobile.yaml").read_text())
    params = parameters(profile)
    fixed = parameters(yaml.safe_load((baseline / "robot.local.yaml").read_text()))
    if len(params["joints"]) != 18 or params["joints"] != fixed["joints"]:
        raise ValueError("Fixed-base and shared joint order must agree")
    if params["waist_reference_enabled"]:
        raise ValueError("The fixed-base three-target profile requires BODY_TRACKING")
    for key in ("base_odom_topic", "base_cmd_vel_topic", "base_odom_timeout"):
        params.pop(key)
    task_path = dest / "fixed_base_humble.info"
    params.update(info_file_name=fixed["info_file_name"], task_file_path=str(task_path),
                  ocs2_library_folder=str(library))
    task = fixed_task((shared / "omni_mobile_humble.info").read_text(),
                      (baseline / "fixed_base_humble.info").read_text(), library)
    library.mkdir(parents=True, exist_ok=True)
    dest.mkdir(parents=True, exist_ok=True)
    task_path.write_text(task)
    (dest / "robot.fixed.yaml").write_text(yaml.safe_dump(profile, sort_keys=False))


if __name__ == "__main__":
    main()
