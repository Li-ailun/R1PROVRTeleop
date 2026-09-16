"""Run the existing split-body launch with deterministic controller loading."""

import importlib.util
import os
import sys
from collections import OrderedDict

REAL_STARTUP_SETTLE_SECONDS = 2.0


def real_robot_description_remap():
    """Route local model data without consuming the Orin global description."""
    return (
        ("/robot_description", "/r1pro/ocs2/robot_description"),
        ("/controller_manager/robot_description",
         "/r1pro/real/control_robot_description"),
    )


def parse_launch_overrides(arguments):
    """Parse ROS launch ``name:=value`` overrides without invoking ros2 CLI."""
    parsed = OrderedDict()
    for argument in arguments:
        if argument.count(":=") < 1 or argument.startswith(":=") or argument.endswith(":="):
            raise ValueError(
                f"malformed launch argument {argument!r}; expected name:=value")
        name, value = argument.split(":=", maxsplit=1)
        parsed[name] = value
    return tuple(parsed.items())


def force_real_wall_clock(control_context):
    """Keep the Isaac topic hardware adapter but never wait for an Isaac clock."""
    control_context.use_sim_time = False
    return control_context


def split_controller_stack(controller_stack_nodes):
    """Separate the JSB spawner, which the upstream helper appends last."""
    if not controller_stack_nodes:
        raise ValueError("joint_state_broadcaster spawner is missing")
    return list(controller_stack_nodes[:-1]), controller_stack_nodes[-1]


def _load_split_body_launch():
    from ament_index_python.packages import get_package_share_directory

    launch_dir = os.path.join(
        get_package_share_directory("ocs2_arm_controller"), "launch")
    launch_path = os.path.join(launch_dir, "split_body.launch.py")
    sys.path.insert(0, launch_dir)
    spec = importlib.util.spec_from_file_location(
        "r1pro_real_split_body_launch", launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    from launch import LaunchDescription, LaunchService
    from launch.actions import (
        EmitEvent,
        GroupAction,
        LogInfo,
        RegisterEventHandler,
        SetLaunchConfiguration,
        TimerAction,
    )
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown
    from launch_ros.actions import SetRemap

    module = _load_split_body_launch()
    original_build_context = module.ocs2_common.build_ocs2_control_context
    original_assemble = module.ocs2_common.assemble_nodes

    def build_real_control_context(context):
        control_context = force_real_wall_clock(original_build_context(context))
        print(
            "[INFO] Real bridge: forcing use_sim_time=false while retaining "
            f"the {control_context.hardware!r} topic hardware backend")
        return control_context

    def assemble_sequentially(ctx, *, rviz_node, controller_stack_nodes,
                              main_spawner, extra_spawners,
                              optional_nodes=None):
        base_nodes, joint_state_spawner = split_controller_stack(
            controller_stack_nodes)
        nodes = original_assemble(
            ctx,
            rviz_node=rviz_node,
            controller_stack_nodes=base_nodes,
            main_spawner=None,
            extra_spawners=[],
            optional_nodes=optional_nodes,
        )

        next_spawners = ([main_spawner] if main_spawner is not None else [])
        next_spawners.extend(extra_spawners)

        def after_joint_state_spawner(event, _context):
            if event.returncode != 0:
                return [
                    LogInfo(msg=(
                        "[ERROR] joint_state_broadcaster failed; refusing to "
                        "start OCS2 controller concurrently")),
                    EmitEvent(event=Shutdown(
                        reason="joint_state_broadcaster spawner failed")),
                ]
            return [LogInfo(msg=(
                "[PASS] joint_state_broadcaster finished; starting OCS2 "
                "controller spawner sequentially"))] + next_spawners

        startup_actions = []
        if next_spawners:
            startup_actions.append(RegisterEventHandler(OnProcessExit(
                target_action=joint_state_spawner,
                on_exit=after_joint_state_spawner,
            )))
        startup_actions.extend([
            LogInfo(msg=(
                "[INFO] Real bridge: allowing "
                f"{REAL_STARTUP_SETTLE_SECONDS:.1f}s for DDS discovery before "
                "loading controllers")),
            TimerAction(
                period=REAL_STARTUP_SETTLE_SECONDS,
                actions=[joint_state_spawner],
            ),
        ])

        description_remaps = real_robot_description_remap()
        description_dst = description_remaps[0][1]
        return [GroupAction(actions=[
            *[SetRemap(src=src, dst=dst) for src, dst in description_remaps],
            LogInfo(msg=(
                "[INFO] Real bridge: isolated planning robot_description on "
                f"{description_dst}")),
            *nodes,
            *startup_actions,
        ])]

    module.ocs2_common.build_ocs2_control_context = build_real_control_context
    module.ocs2_common.assemble_nodes = assemble_sequentially
    overrides = parse_launch_overrides(sys.argv[1:])
    upstream_description = module.generate_launch_description()
    configured_description = LaunchDescription(
        [SetLaunchConfiguration(name, value) for name, value in overrides]
        + list(upstream_description.entities))
    launch_service = LaunchService(argv=sys.argv[1:], noninteractive=True)
    launch_service.include_launch_description(configured_description)
    raise SystemExit(launch_service.run())


if __name__ == "__main__":
    main()
