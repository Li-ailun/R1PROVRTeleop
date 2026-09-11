# Porting status

## 2026-09-03 baseline

| Component | Source | Humble status | Policy |
|---|---|---|---|
| R1 Pro description | FiveAges | builds; generated URDF passes `check_urdf` | keep unmodified |
| OCS2 core/mobile manipulator | legubiao | full R1 Pro dependency closure builds successfully (27 packages total) | keep algorithm unmodified |
| topic_based_ros2_control | FiveAges | builds after Humble API port; supports explicit simulator joint sign correction | keep the correction at the simulator boundary |
| ocs2_arm_controller | FiveAges | builds successfully on Humble after API-only port | use as public controller baseline |
| ocs2_wbc_controller | FiveAges binary release only | public source absent | replace explicitly, do not impersonate upstream |

Observed Jazzy/Humble API differences:

1. `hardware_interface/types/hardware_component_interface_params.hpp` is absent in Humble.
2. Humble loaned state interfaces use `get_value()` instead of `get_optional()`.
3. Humble `LoanedCommandInterface::set_value()` returns `void`, not `bool`.
4. `ros_testing` is a test-only dependency and is bypassed with `BUILD_TESTING=OFF`.

Verified fixed-base controlled joint order:

```text
torso_joint1..4,
left_joint1..7,
right_joint1..7
```

Verified end-effector frames: `left_gripper_center`, `right_gripper_center`.

The pruned FiveAges Isaac closure is stored at `vendor/robot_usds`; its R1 Pro entry stage is
`humanoid/Galaxea_R1/env_r1pro/empty.usd`. The exact 25-layer closure is recorded in
`USD_RUNTIME_CLOSURE.txt`.

## Runtime verification

- The fixed-base Pinocchio model initializes with `nq=18`, `nv=18`.
- The controller enters OCS2 mode and executes MPC successfully.
- A 50 Hz MPC period was marginal on this machine (typically 20--23 ms), so the
  isolated experiment overlay requests 40 Hz without changing solver mathematics.
- The FiveAges R1 Pro USD contains the original ROS JointState graph, articulation
  controller, steering-wheel graph, and an environment floor.
- Its node namespace and topic attributes resolve to `/isaac/joint_states` and
  `/isaac/joint_command`, matching the R1 Pro ros2_control Xacro.

The USD/URDF contract audit found one coordinate mismatch. In the USD,
`right_joint2` has a 180-degree Z rotation on its joint frame, so its physical
axis is `-X` and its limits are approximately `[-10 deg, +180 deg]`. The URDF
uses `+X` and `[-180 deg, +10 deg]`. The Isaac ros2_control Xacro therefore sets
`joint_sign_flips=right_joint2`; `topic_based_ros2_control` applies the sign in
both feedback and command directions. This preserves the upstream URDF and OCS2
coordinate convention.

The clean-restart interactive test passed after this correction: dragging the
right Isaac target drives the right arm toward that target, the torso participates
in the 18-DoF solution, and the left end effector remains on its unchanged target.

The chassis remains present in Isaac, but is not part of the 18-dimensional
`fixed_base` OCS2 state. Base participation requires the unavailable public-source
`ocs2_wbc_controller` implementation or a separately identified equivalent.

The `env_r1pro/empty.usd` file references a sibling FiveAges environment asset at
`environment/fiveages_env/background/Grid/default_environment.usd`, which is not
present in the pulled `robot_usds` snapshot. The Isaac launcher therefore creates
only a local collision ground plane when that payload cannot compose. This does
not modify robot/control semantics and prevents the articulation from falling.

## Isaac closed-loop result

The localhost-only Isaac test passed end to end:

1. Isaac published all 28 simulated joints on `/isaac/joint_states`.
2. `topic_based_ros2_control` initialized its commands from that feedback.
3. `ocs2_arm_controller` and `joint_state_broadcaster` became active.
4. FSM command `3` transitioned HOLD to OCS2.
5. A small left end-effector target produced `/isaac/joint_command` containing
   nonzero commands for all four torso joints and both seven-joint arms.
6. Subsequent `/isaac/joint_states` feedback showed nonzero torso and bilateral
   arm motion, proving the command reached the Isaac articulation.

This verifies dual-arm + torso fixed-base participation. It does not verify base
participation, because the locked scope is FiveAges R1 Pro `fixed_base`.

Both runtime entry points use non-blocking `flock` instance locks. Starting a
second Isaac or controller process now fails immediately, preventing multiple
`topic_based_ros2_control` publishers from fighting over `/isaac/joint_command`.
