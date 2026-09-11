#!/usr/bin/env python3

import argparse
import copy
import os
import subprocess
import sys

import rclpy

from rclpy.node import Node as RclpyNode
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from sensor_msgs.msg import JointState
from teleoperation_msg_ros2.msg import VrPose

from launch import LaunchDescription, LaunchService
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    ExecuteProcess,
    RegisterEventHandler,
    EmitEvent,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    EnvironmentVariable,
)

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# ============================================================
# Configuration
# ============================================================

OFFICIAL_LAUNCH = (
    "/home/nvidia/galaxea/install/teleoperation_ros2/"
    "share/teleoperation_ros2/launch/"
    "vr_teleoperation_whole_body.launch.py"
)


# ============================================================
# Torso resume-offset bridge
#
# This is the already physically validated implementation.
# ============================================================

def vec4(msg):
    if len(msg.position) < 4:
        return None

    return [
        float(msg.position[i])
        for i in range(4)
    ]


def fmt(v):
    if v is None:
        return "None"

    return "[" + ", ".join(
        f"{x:+.6f}" for x in v
    ) + "]"


class TorsoResumeOffsetBridge(RclpyNode):

    def __init__(self):
        super().__init__(
            "r1pro_torso_resume_offset_bridge"
        )

        qos_sensor = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        qos_official_target = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        qos_output = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(
            VrPose,
            "/vr_pose",
            self.on_vr_pose,
            qos_sensor,
        )

        self.create_subscription(
            JointState,
            "/hdas/feedback_torso",
            self.on_feedback,
            qos_sensor,
        )

        self.create_subscription(
            JointState,
            "/motion_target/target_joint_state_torso_official",
            self.on_official_target,
            qos_official_target,
        )

        self.pub = self.create_publisher(
            JointState,
            "/motion_target/target_joint_state_torso",
            qos_output,
        )

        self.mode = None
        self.prev_mode = None

        self.latest_feedback = None

        self.offset = [
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        self.hold_seen = False
        self.total_reset_active = False

        self.get_logger().info(
            "Torso resume-offset bridge started."
        )

        self.get_logger().info(
            "official: "
            "/motion_target/"
            "target_joint_state_torso_official"
        )

        self.get_logger().info(
            "output  : "
            "/motion_target/"
            "target_joint_state_torso"
        )

    def on_feedback(self, msg):

        q = vec4(msg)

        if q is not None:
            self.latest_feedback = q

    def on_vr_pose(self, msg):

        new_mode = int(msg.control_mode)
        reset = bool(msg.need_reset_to_init)

        self.prev_mode = self.mode
        self.mode = new_mode

        # ----------------------------------------------------
        # Explicit total reset:
        # preserve original Galaxea reset semantics.
        # ----------------------------------------------------

        if reset:

            if not self.total_reset_active:
                self.get_logger().warn(
                    "need_reset_to_init=true -> "
                    "TOTAL RESET BYPASS; "
                    "offset cleared."
                )

            self.total_reset_active = True

            self.offset = [
                0.0,
                0.0,
                0.0,
                0.0,
            ]

            self.hold_seen = False

            return

        if self.total_reset_active and not reset:

            self.get_logger().info(
                "Total reset signal released."
            )

            self.total_reset_active = False

        # ----------------------------------------------------
        # Official mode2 HOLD.
        # ----------------------------------------------------

        if new_mode == 2:

            self.hold_seen = True

            if self.prev_mode != 2:

                self.get_logger().info(
                    "0 -> 2 HOLD detected. "
                    f"feedback="
                    f"{fmt(self.latest_feedback)}"
                )

        # ----------------------------------------------------
        # Resume event.
        # Actual re-anchor waits for first official target.
        # ----------------------------------------------------

        if (
            self.prev_mode == 2
            and new_mode == 0
            and not self.total_reset_active
        ):

            self.get_logger().info(
                "2 -> 0 RESUME detected. "
                "Waiting for first official "
                "torso target..."
            )

    def on_official_target(self, msg):

        q_off = vec4(msg)

        if q_off is None:

            self.get_logger().warn(
                "Official torso JointState "
                "has fewer than 4 positions."
            )

            return

        # ----------------------------------------------------
        # TOTAL RESET:
        # exact official pass-through.
        # ----------------------------------------------------

        if self.total_reset_active:

            out = copy.deepcopy(msg)

            self.pub.publish(out)

            return

        # ----------------------------------------------------
        # During official mode2 HOLD:
        # do not generate additional torso commands.
        # ----------------------------------------------------

        if self.mode == 2:
            return

        # ----------------------------------------------------
        # First target after HOLD -> ACTIVE:
        #
        # offset = feedback - official_first
        #
        # corrected_first =
        # official_first + offset =
        # feedback
        # ----------------------------------------------------

        if self.hold_seen:

            if self.latest_feedback is None:

                self.get_logger().warn(
                    "Resume target received "
                    "but torso feedback is unavailable; "
                    "holding output."
                )

                return

            self.offset = [
                self.latest_feedback[i] - q_off[i]
                for i in range(4)
            ]

            corrected0 = [
                q_off[i] + self.offset[i]
                for i in range(4)
            ]

            self.get_logger().info(
                "\n"
                "========== TORSO RE-ANCHOR ==========\n"
                f"feedback     = "
                f"{fmt(self.latest_feedback)}\n"
                f"official_0   = "
                f"{fmt(q_off)}\n"
                f"new offset   = "
                f"{fmt(self.offset)}\n"
                f"corrected_0  = "
                f"{fmt(corrected0)}\n"
                "====================================="
            )

            self.hold_seen = False

        # ----------------------------------------------------
        # Normal corrected output.
        # ----------------------------------------------------

        out = copy.deepcopy(msg)

        p = list(out.position)

        for i in range(4):

            p[i] = (
                q_off[i]
                + self.offset[i]
            )

        out.position = p

        self.pub.publish(out)


def run_bridge_only():

    rclpy.init()

    node = TorsoResumeOffsetBridge()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


# ============================================================
# Compensated whole-body launch
#
# This duplicates the ORIGINAL official launch parameters.
# Only deliberate change:
#
# /vr_controller:
#
# target_joint_state_torso
#       ->
# target_joint_state_torso_official
#
# and starts the embedded bridge.
# ============================================================

def check_whole_body_key(
    context,
    *args,
    **kwargs
):

    key = LaunchConfiguration(
        "GALAXEA_WHOLE_BODY_TELEOPATION_KEY"
    ).perform(context)

    if not key:

        raise RuntimeError(
            "[ERROR] "
            "GALAXEA_WHOLE_BODY_TELEOPATION_KEY "
            "is empty. "
            "Please set the environment variable."
        )


def generate_compensated_launch():

    pkg_path = FindPackageShare(
        "teleoperation_ros2"
    )

    # --------------------------------------------------------
    # Embedded bridge is launched from THIS SAME FILE.
    # --------------------------------------------------------

    bridge_process = ExecuteProcess(
        cmd=[
            sys.executable,
            os.path.realpath(__file__),
            "--bridge-only",
        ],
        output="screen",
    )

    # If the bridge unexpectedly dies,
    # stop compensated teleoperation too.
    bridge_exit_guard = RegisterEventHandler(
        OnProcessExit(
            target_action=bridge_process,
            on_exit=[
                EmitEvent(
                    event=Shutdown(
                        reason=(
                            "Torso compensation bridge exited"
                        )
                    )
                )
            ],
        )
    )

    vr_receiver = Node(
        package="teleoperation_ros2",
        executable="vr_vr_data_receiver_node",
        name="vr_data_receiver",
        output="screen",

        parameters=[
            {
                "robot_name":
                LaunchConfiguration(
                    "robot_name"
                )
            },
            {
                "enable_engage_by_operator":
                LaunchConfiguration(
                    "enable_engage_by_operator"
                )
            },
        ],
    )

    vr_controller = Node(
        package="teleoperation_ros2",
        executable="vr_vr_controller_node",
        name="vr_controller",
        output="screen",

        # ====================================================
        # ONLY functional modification to official controller.
        # ====================================================

        remappings=[
            (
                "/motion_target/"
                "target_joint_state_torso",

                "/motion_target/"
                "target_joint_state_torso_official",
            ),
        ],

        parameters=[
            {
                "robot_name":
                LaunchConfiguration(
                    "robot_name"
                )
            },
            {
                "enable_engage_by_operator":
                LaunchConfiguration(
                    "enable_engage_by_operator"
                )
            },
            {
                "gripper_openning_threshold":
                LaunchConfiguration(
                    "gripper_openning_threshold"
                )
            },
            {
                "gripper_closing_threshold":
                LaunchConfiguration(
                    "gripper_closing_threshold"
                )
            },
            {
                "enable_torso_tracking":
                LaunchConfiguration(
                    "enable_torso_tracking"
                )
            },
            {
                "gripper_pressed_closing":
                LaunchConfiguration(
                    "gripper_pressed_closing"
                )
            },
            {
                "arm_length_ratio":
                LaunchConfiguration(
                    "arm_length_ratio"
                )
            },
            {
                "GALAXEA_WHOLE_BODY_TELEOPATION_KEY":
                LaunchConfiguration(
                    "GALAXEA_WHOLE_BODY_TELEOPATION_KEY"
                )
            },

            {
                "R1_left_urdf":
                LaunchConfiguration(
                    "R1_left_urdf"
                )
            },
            {
                "R1_right_urdf":
                LaunchConfiguration(
                    "R1_right_urdf"
                )
            },

            {
                "R1PRO_left_urdf":
                LaunchConfiguration(
                    "R1PRO_left_urdf"
                )
            },
            {
                "R1PRO_right_urdf":
                LaunchConfiguration(
                    "R1PRO_right_urdf"
                )
            },

            {
                "R1LITE_left_urdf":
                LaunchConfiguration(
                    "R1LITE_left_urdf"
                )
            },
            {
                "R1LITE_right_urdf":
                LaunchConfiguration(
                    "R1LITE_right_urdf"
                )
            },

            {
                "vr_initializer_left_target_joint_states_r1":
                [
                    1.57,
                    2.75,
                    -2.3,
                    0.00,
                    0.00,
                    0.00,
                ]
            },

            {
                "vr_initializer_right_target_joint_states_r1":
                [
                    -1.57,
                    2.75,
                    -2.3,
                    0.00,
                    0.00,
                    0.00,
                ]
            },

            {
                "vr_initializer_torso_target_joint_states_r1":
                [
                    0.3507,
                    -0.7681,
                    -0.6094,
                    0.0,
                ]
            },

            {
                "vr_initializer_left_target_joint_states_r1pro":
                [
                    0.25,
                    0.0,
                    0.0,
                    -2.018,
                    0.0,
                    0.0,
                    0.0,
                ]
            },

            {
                "vr_initializer_right_target_joint_states_r1pro":
                [
                    0.25,
                    0.0,
                    0.0,
                    -2.018,
                    0.0,
                    0.0,
                    0.0,
                ]
            },

            {
                "vr_initializer_torso_target_joint_states_r1pro":
                [
                    0.47,
                    -1.12,
                    -1.24,
                    0.00,
                ]
            },

            {
                "vr_initializer_left_target_joint_states_r1lite":
                [
                    0.0,
                    0.08,
                    -0.0,
                    -0.08,
                    0.0,
                    0.0,
                ]
            },

            {
                "vr_initializer_right_target_joint_states_r1lite":
                [
                    0.0,
                    0.08,
                    -0.0,
                    -0.08,
                    0.0,
                    0.0,
                ]
            },

            {
                "vr_initializer_torso_target_joint_states_r1lite":
                [
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                ]
            },
        ],
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            "robot_name",
            default_value="R1PRO",
        ),

        DeclareLaunchArgument(
            "gripper_openning_threshold",
            default_value="80.0",
        ),

        DeclareLaunchArgument(
            "gripper_closing_threshold",
            default_value="0.0",
        ),

        DeclareLaunchArgument(
            "enable_engage_by_operator",
            default_value="false",
        ),

        DeclareLaunchArgument(
            "enable_torso_tracking",
            default_value="true",
        ),

        DeclareLaunchArgument(
            "gripper_pressed_closing",
            default_value="false",
        ),

        DeclareLaunchArgument(
            "arm_length_ratio",
            default_value="1.0",
        ),

        DeclareLaunchArgument(
            "GALAXEA_WHOLE_BODY_TELEOPATION_KEY",

            default_value=EnvironmentVariable(
                "GALAXEA_WHOLE_BODY_TELEOPATION_KEY",
                default_value="",
            ),
        ),

        DeclareLaunchArgument(
            "R1_left_urdf",

            default_value=PathJoinSubstitution([
                pkg_path,
                "config/urdf/"
                "r1_v2_1_0_floating_left.urdf",
            ]),
        ),

        DeclareLaunchArgument(
            "R1_right_urdf",

            default_value=PathJoinSubstitution([
                pkg_path,
                "config/urdf/"
                "r1_v2_1_0_floating_right.urdf",
            ]),
        ),

        DeclareLaunchArgument(
            "R1PRO_left_urdf",

            default_value=PathJoinSubstitution([
                pkg_path,
                "config/urdf/"
                "r1_pro_floating_left.urdf",
            ]),
        ),

        DeclareLaunchArgument(
            "R1PRO_right_urdf",

            default_value=PathJoinSubstitution([
                pkg_path,
                "config/urdf/"
                "r1_pro_floating_right.urdf",
            ]),
        ),

        DeclareLaunchArgument(
            "R1LITE_left_urdf",

            default_value=PathJoinSubstitution([
                pkg_path,
                "config/urdf/"
                "r1_lite_floating_left.urdf",
            ]),
        ),

        DeclareLaunchArgument(
            "R1LITE_right_urdf",

            default_value=PathJoinSubstitution([
                pkg_path,
                "config/urdf/"
                "r1_lite_floating_right.urdf",
            ]),
        ),

        OpaqueFunction(
            function=check_whole_body_key
        ),

        # Start bridge before controller.
        bridge_exit_guard,
        bridge_process,

        vr_receiver,
        vr_controller,
    ])


# ============================================================
# Safety preflight:
# Never start another vr_controller on top of a live one.
# ============================================================

def controller_already_running():

    try:

        result = subprocess.run(
            [
                "ros2",
                "node",
                "list",
            ],
            capture_output=True,
            text=True,
            timeout=3,
        )

        nodes = set(
            line.strip()
            for line in result.stdout.splitlines()
            if line.strip()
        )

        return (
            "/vr_controller" in nodes
            or "/vr_data_receiver" in nodes
        )

    except Exception:
        return False


# ============================================================
# Interactive mode selector
# ============================================================

def select_mode():

    print()
    print("========================================")
    print(" R1 Pro Whole-Body VR Teleoperation")
    print("========================================")
    print()
    print("  1  Official mode")
    print("     Original Galaxea behavior")
    print()
    print("  2  Resume-offset compensated mode")
    print("     HOLD -> ACTIVE torso continuity")
    print()
    print("  q  Exit")
    print()

    while True:

        choice = input(
            "Select mode [1/2]: "
        ).strip().lower()

        if choice in (
            "1",
            "2",
            "q",
        ):
            return choice

        print(
            "Invalid input. "
            "Please enter 1, 2, or q."
        )


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--bridge-only",
        action="store_true",
        help=argparse.SUPPRESS,
    )

    args = parser.parse_args()

    if args.bridge_only:

        run_bridge_only()

        return

    choice = select_mode()

    if choice == "q":

        print("Exit.")

        return

    # Avoid duplicate whole-body teleop nodes.
    if controller_already_running():

        print()
        print(
            "[ERROR] /vr_controller or "
            "/vr_data_receiver is already running."
        )

        print(
            "Do NOT start this selector on top "
            "of an existing teleoperation launch."
        )

        print(
            "Stop the existing teleoperation "
            "process/session first."
        )

        sys.exit(2)

    if choice == "1":

        print()
        print(
            "[MODE 1] Starting ORIGINAL "
            "Galaxea whole-body teleoperation."
        )

        print(
            "[MODE 1] No torso compensation."
        )

        os.execvp(
            "ros2",
            [
                "ros2",
                "launch",
                "teleoperation_ros2",
                "vr_teleoperation_whole_body.launch.py",
                "robot_name:=R1PRO",
            ],
        )

    if choice == "2":

        print()
        print(
            "[MODE 2] Starting compensated "
            "whole-body teleoperation."
        )

        print(
            "[MODE 2] "
            "/vr_controller torso output:"
        )

        print(
            "         "
            "/motion_target/"
            "target_joint_state_torso_official"
        )

        print(
            "[MODE 2] "
            "bridge output:"
        )

        print(
            "         "
            "/motion_target/"
            "target_joint_state_torso"
        )

        launch_service = LaunchService()

        launch_service.include_launch_description(
            generate_compensated_launch()
        )

        return_code = launch_service.run()

        sys.exit(return_code)


if __name__ == "__main__":
    main()
