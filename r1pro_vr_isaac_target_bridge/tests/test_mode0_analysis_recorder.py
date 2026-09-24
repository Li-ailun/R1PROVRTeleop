import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

from geometry_msgs.msg import Twist
from std_msgs.msg import String


SOURCE = Path(__file__).resolve().parents[1] / "scripts" / "mode0_analysis_recorder.py"
SPEC = importlib.util.spec_from_file_location("sim_mode0_analysis_recorder", SOURCE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def make_recorder(control_mode):
    recorder = MODULE.Mode0AnalysisRecorder.__new__(MODULE.Mode0AnalysisRecorder)
    recorder.control_mode = control_mode
    recorder.vr_frame = None
    recorder.latest = {}
    recorder.rows = 0
    recorder.event_observations = []
    recorder.events = SimpleNamespace(
        observe=lambda *args: recorder.event_observations.append(args))
    recorder.store = lambda key, message: recorder.latest.__setitem__(key, (message, 0.0))
    recorder.write_row = lambda: setattr(recorder, "rows", recorder.rows + 1)
    return recorder


def test_cmd_vel_is_written_only_in_mode_zero():
    recorder = make_recorder(control_mode=2)
    recorder.cmd_vel_cb(Twist())
    assert recorder.rows == 0

    recorder.control_mode = 0
    recorder.cmd_vel_cb(Twist())
    assert recorder.rows == 1


def test_vr_frame_updates_mode_and_velocity_payload():
    recorder = make_recorder(control_mode=None)
    frame = {"control_mode": 0, "x_vel": 0.1, "y_vel": -0.2,
             "angular_vel": 0.3, "poses": {}}

    recorder.vr_frame_cb(String(data=json.dumps(frame)))

    assert recorder.control_mode == 0
    assert recorder.vr_frame == frame
    assert "vr_frame" in recorder.latest


def test_csv_schema_matches_core_real_bridge_analysis_fields():
    fields = MODULE.Mode0AnalysisRecorder.make_fieldnames()
    for field in ("vr_x_vel", "vr_y_vel", "vr_angular_vel",
                  "body_target_px", "odom_yaw", "cmd_vel_wz",
                  "joint_command_torso_joint1",
                  "joint_measured_right_joint7"):
        assert field in fields
