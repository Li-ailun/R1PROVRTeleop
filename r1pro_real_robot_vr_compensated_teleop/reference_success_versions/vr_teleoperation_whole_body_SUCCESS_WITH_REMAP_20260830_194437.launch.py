from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, EnvironmentVariable
from launch_ros.substitutions import FindPackageShare


def _check_key(context, *args, **kwargs):
    key = LaunchConfiguration('GALAXEA_WHOLE_BODY_TELEOPATION_KEY').perform(context)
    if not key:
        raise RuntimeError("[ERROR] GALAXEA_WHOLE_BODY_TELEOPATION_KEY is empty. Please set the environment variable "
                           "GALAXEA_WHOLE_BODY_TELEOPATION_KEY, or explicitly pass it during launch "
                           "using GALAXEA_WHOLE_BODY_TELEOPATION_KEY:=...")


def generate_launch_description():
    pkg_path = FindPackageShare('teleoperation_ros2')

    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='R1PRO'),
        DeclareLaunchArgument('gripper_openning_threshold', default_value='80.0'),
        DeclareLaunchArgument('gripper_closing_threshold', default_value='0.0'),
        DeclareLaunchArgument('enable_engage_by_operator', default_value='false'),
        DeclareLaunchArgument('enable_torso_tracking', default_value='true'),
        DeclareLaunchArgument('gripper_pressed_closing', default_value='false'),
        DeclareLaunchArgument('arm_length_ratio', default_value='1.0'),
        DeclareLaunchArgument('GALAXEA_WHOLE_BODY_TELEOPATION_KEY',
                              default_value=EnvironmentVariable('GALAXEA_WHOLE_BODY_TELEOPATION_KEY',
                                                                default_value='')),
        DeclareLaunchArgument('R1_left_urdf',
                              default_value=PathJoinSubstitution([pkg_path,
                                                                  'config/urdf/r1_v2_1_0_floating_left.urdf'])),
        DeclareLaunchArgument('R1_right_urdf',
                              default_value=PathJoinSubstitution(
                                  [pkg_path, 'config/urdf/r1_v2_1_0_floating_right.urdf'])),
        DeclareLaunchArgument('R1PRO_left_urdf',
                              default_value=PathJoinSubstitution([pkg_path, 'config/urdf/r1_pro_floating_left.urdf'])),
        DeclareLaunchArgument('R1PRO_right_urdf',
                              default_value=PathJoinSubstitution([pkg_path, 'config/urdf/r1_pro_floating_right.urdf'])),
        DeclareLaunchArgument('R1LITE_left_urdf',
                              default_value=PathJoinSubstitution([pkg_path, 'config/urdf/r1_lite_floating_left.urdf'])),
        DeclareLaunchArgument('R1LITE_right_urdf',
                              default_value=PathJoinSubstitution([pkg_path,
                                                                  'config/urdf/r1_lite_floating_right.urdf'])),
        DeclareLaunchArgument('R1LITE_left_urdf',
                              default_value=PathJoinSubstitution([pkg_path, 'config/urdf/r1_lite_floating_left.urdf'])),
        DeclareLaunchArgument('R1LITE_right_urdf',
                              default_value=PathJoinSubstitution([pkg_path,
                                                                  'config/urdf/r1_lite_floating_right.urdf'])),
        OpaqueFunction(function=_check_key),
        Node(package='teleoperation_ros2',
             executable='vr_vr_data_receiver_node',
             name='vr_data_receiver',
             output='screen',
             parameters=[
                 {
                     'robot_name': LaunchConfiguration('robot_name')
                 },
                 {
                     'enable_engage_by_operator': LaunchConfiguration('enable_engage_by_operator')
                 },
             ]),
        Node(
            package='teleoperation_ros2',
            executable='vr_vr_controller_node',
            name='vr_controller',
            output='screen',
            remappings=[
                ('/motion_target/target_joint_state_torso',
                 '/motion_target/target_joint_state_torso_official'),
            ],
            # prefix='gdb --ex run --args',
            parameters=[{
                'robot_name': LaunchConfiguration('robot_name')
            }, {
                'enable_engage_by_operator': LaunchConfiguration('enable_engage_by_operator')
            }, {
                'gripper_openning_threshold': LaunchConfiguration('gripper_openning_threshold')
            }, {
                'gripper_closing_threshold': LaunchConfiguration('gripper_closing_threshold')
            }, {
                'enable_torso_tracking': LaunchConfiguration('enable_torso_tracking')
            }, {
                'gripper_pressed_closing': LaunchConfiguration('gripper_pressed_closing')
            }, {
                'arm_length_ratio': LaunchConfiguration('arm_length_ratio')
            }, {
                'GALAXEA_WHOLE_BODY_TELEOPATION_KEY': LaunchConfiguration('GALAXEA_WHOLE_BODY_TELEOPATION_KEY')
            }, {
                'R1_left_urdf': LaunchConfiguration('R1_left_urdf')
            }, {
                'R1_right_urdf': LaunchConfiguration('R1_right_urdf')
            }, {
                'R1PRO_left_urdf': LaunchConfiguration('R1PRO_left_urdf')
            }, {
                'R1PRO_right_urdf': LaunchConfiguration('R1PRO_right_urdf')
            }, {
                'R1LITE_left_urdf': LaunchConfiguration('R1LITE_left_urdf')
            }, {
                'R1LITE_right_urdf': LaunchConfiguration('R1LITE_right_urdf')
            }, {
                'vr_initializer_left_target_joint_states_r1': [1.57, 2.75, -2.3, 0.00, 0.00, 0.00]
            }, {
                'vr_initializer_right_target_joint_states_r1': [-1.57, 2.75, -2.3, 0.00, 0.00, 0.00]
            }, {
                'vr_initializer_torso_target_joint_states_r1': [0.3507, -0.7681, -0.6094, 0.0]
            }, {
                'vr_initializer_left_target_joint_states_r1pro': [0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0]
            }, {
                'vr_initializer_right_target_joint_states_r1pro': [0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0]
            }, {
                'vr_initializer_torso_target_joint_states_r1pro': [0.47, -1.12, -1.24, 0.00]
            }, {
                'vr_initializer_left_target_joint_states_r1lite': [0.0, 0.08, -0.0, -0.08, 0.0, 0.0]
            }, {
                'vr_initializer_right_target_joint_states_r1lite': [0.0, 0.08, -0.0, -0.08, 0.0, 0.0]
            }, {
                'vr_initializer_torso_target_joint_states_r1lite': [0.0, 0.0, 0.0, 0.0]
            }],
        ),
    ])
