import importlib.util
from pathlib import Path


SOURCE = Path(__file__).resolve().parents[1] / "scripts" / "vr_pose_to_isaac_targets.py"
SPEC = importlib.util.spec_from_file_location("asymmetric_gate", SOURCE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def make_gate():
    return MODULE.BodyHorizontalGate(
        window_sec=0.30,
        activation_threshold_m=0.005,
        enter_ratio=1.8,
        lateral_enter_ratio=0.8,
        hold_ratio=0.8,
        release_threshold_m=0.002,
    )


def test_forward_requires_stronger_dominance_than_lateral_motion():
    gate = make_gate()
    gate.update(0.0091, 0.005, 0.0)
    assert gate.state == gate.FORWARD_BACK

    gate.reset()
    gate.update(0.006, 0.005, 0.0)
    assert gate.state == gate.LEFT_RIGHT


def test_gap_between_forward_and_lateral_regions_remains_none():
    gate = make_gate()
    gate.update(0.007, 0.005, 0.0)
    assert gate.state == gate.NONE

