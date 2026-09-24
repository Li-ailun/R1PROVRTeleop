from geometry_msgs.msg import Twist

from r1pro_real_bridge.mode0_analysis_recorder import Mode0AnalysisRecorder


def make_recorder(control_mode):
    recorder = Mode0AnalysisRecorder.__new__(Mode0AnalysisRecorder)
    recorder.control_mode = control_mode
    recorder.stored = []
    recorder.rows = 0
    recorder.store = lambda key, message: recorder.stored.append((key, message))
    recorder.write_row = lambda: setattr(recorder, "rows", recorder.rows + 1)
    return recorder


def test_cmd_vel_is_not_recorded_outside_mode_zero():
    recorder = make_recorder(control_mode=2)

    recorder.cmd_vel_cb(Twist())

    assert recorder.rows == 0
    assert recorder.stored[0][0] == "cmd_vel"


def test_each_cmd_vel_frame_is_recorded_in_mode_zero():
    recorder = make_recorder(control_mode=0)

    recorder.cmd_vel_cb(Twist())
    recorder.cmd_vel_cb(Twist())

    assert recorder.rows == 2

