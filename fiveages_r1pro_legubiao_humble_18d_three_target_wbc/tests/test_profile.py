import re
import shutil
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
SHARED = ROOT.parent / "fiveages_r1pro_legubiao_humble_21d_three_target_wbc"
BASELINE = ROOT.parent / "fiveages_r1pro_legubiao_humble_18d_dual_target_wbc"


def render(dest, baseline=BASELINE):
    return subprocess.run([sys.executable, str(ROOT / "scripts/render_fixed_profile.py"),
                           str(SHARED), str(dest), "--baseline", str(baseline)],
                          capture_output=True, text=True)


def test_fixed_three_target_profile(tmp_path):
    result = render(tmp_path)
    assert result.returncode == 0, result.stderr
    params = yaml.safe_load((tmp_path / "robot.fixed.yaml").read_text())["control"]["patch"]["ocs2_arm_controller"]["ros__parameters"]
    assert params["info_file_name"] == "fixed_base" and not params["waist_reference_enabled"]
    assert not any(key.startswith("base_") for key in params)
    assert params["update_rate"] == 100 and params["mpc_frequency"] == 40
    assert params["home_1"][7] == params["home_1"][14] == -2.018
    assert params["joints"] == [f"{side}_joint{i+1}" for side, n in (("torso",4), ("left",7), ("right",7)) for i in range(n)]
    path = Path(params["task_file_path"])
    assert path == tmp_path / "fixed_base_humble.info"
    task = path.read_text()
    assert re.search(r"manipulatorModelType\s+0\b", task)
    assert re.search(r"baseReference\s*\{\s*activate\s+false", task)
    assert all(re.search(key+r"\s*\{\s*activate\s+true",task)
               for key in ("elbowDirection", "bodyWorkspace", "bodyTracking"))
    assert 'holdEntryReference true' in task and '"torso_link4"' in task
    assert 'recompileLibraries              true' in task
    assert Path(params["ocs2_library_folder"]).parent == tmp_path


def test_mismatched_joint_order_rejected(tmp_path):
    baseline = tmp_path / "bad"
    (baseline / "config").mkdir(parents=True)
    shutil.copy(BASELINE / "config/fixed_base_humble.info", baseline / "config")
    src = (BASELINE / "config/robot.local.yaml").read_text()
    (baseline / "config/robot.local.yaml").write_text(src.replace("left_joint1", "left_joint2"))
    result = render(tmp_path, baseline)
    assert result.returncode and "joint order" in result.stderr
    assert not (tmp_path / "robot.fixed.yaml").exists()
