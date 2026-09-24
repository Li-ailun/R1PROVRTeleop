from r1pro_real_bridge.mode0_analysis_recorder import Mode0AnalysisRecorder


def test_csv_contains_vr_velocity_inputs_and_base_command_chain():
    fields = Mode0AnalysisRecorder.make_fieldnames()

    for name in (
        "vr_x_vel",
        "vr_y_vel",
        "vr_angular_vel",
        "cmd_vel_vx",
        "cmd_vel_vy",
        "cmd_vel_wz",
        "robot_base_vx",
        "robot_base_vy",
        "robot_base_wz",
    ):
        assert name in fields

