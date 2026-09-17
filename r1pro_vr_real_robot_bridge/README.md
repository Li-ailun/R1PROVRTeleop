# R1 Pro VR real-robot bridge

Pure ROS 2 adapter between the validated 21D three-target OCS2 controller and
the official R1 Pro interfaces. Isaac Sim is not started or required.

The existing WBC remains read-only and retains this definition:

```text
state = [base x, base y, base yaw, torso4, left7, right7]
input = [base vx, base vy, base wz, torso dq4, left dq7, right dq7]
```

The `teleoperation_msg_ros2/VrPose` definition is sourced read-only from the
repository-local
`/home/lixiang/PROJECT/R1PROVRTeleop/r1pro_ros_ws/install/setup.bash` by default.

## Data path

```text
localization odom + HDAS upper-body feedback
  -> state adapter -> unchanged local ros2_control/OCS2
  -> command adapter -> official motion_target topics
```

The names `/isaac/joint_states` and `/isaac/joint_command` are internal
compatibility ports required by the existing read-only model Xacro. No Isaac
process or simulator data participates. The adapters cancel the Xacro's
Isaac-only `right_joint2` sign conversion at both boundaries.

## Defaults

- ROS domain: `0`, LAN discovery enabled.
- real motion output: **disabled**.
- dry-run mode: **enabled** (no official motion messages are published).
- body-to-base compensation: **disabled**.
- controller/MPC rates remain 100/40 Hz.
- upper-body inter-frame command limit: **8 degrees per joint**.
- VR reset completion: every upper-body joint within **2 degrees** for
  **0.5 seconds**, with a **15 second** timeout.

If any torso or arm desired joint changes by more than this limit relative to
the last accepted frame, the complete upper-body frame is rejected, the base
command is forced to zero, and the command adapter latches in `HOLD`. The
terminal prints a red `JOINT STEP SAFETY` error containing the joint and both
angles. The monitor also renders joint-step HOLD status in red. Repeated FSM 3
messages do not clear the latch. Recovery requires leaving FSM 3 and then
entering FSM 3 again; only on re-entry is the guard reinitialized from the
latest measured 18-joint pose.

Only VR `control_mode=0` may forward OCS2 commands to the robot. In mode 2
(and every other nonzero or unavailable mode), upper-body OCS2 commands are
not published and the adapter continuously publishes zero chassis velocity.
On each transition into mode 0, the VR bridge first publishes all three
measured poses as targets and holds them there for 0.5 seconds. Only then does
the transient-local `/r1pro/real/vr_targets_ready` handshake open the command
gate. This prevents a stale pre-anchor policy from reaching the robot during
the mode2-to-mode0 transition.

The real bridge exclusively owns `/fsm_command`: every newly observed VR mode
first forces FSM=2 HOLD. For mode 0, the bridge requests FSM=3 only after the
target handshake, then waits for the new OCS2 session to settle. The real OCS2
launcher loads the controller but intentionally does not force FSM=3.

A `need_reset_to_init: false -> true` edge enters exclusive `RESETTING` and
switches OCS2 to FSM HOLD before publishing the reset trajectory at the
adapter's 100 Hz rate. The target advances at a configurable default maximum
of 20 degrees/second instead of being sent as a single position jump:

```text
torso = [0.47, -1.12, -1.24, 0.0]
left  = [0.25, 0, 0, -2.018, 0, 0, 0]
right = [0.25, 0, 0, -2.018, 0, 0, 0]
```

During reset, OCS2 commands remain blocked and chassis velocity is zero. A
high level held over several VR frames does not retrigger. After completion or
timeout, commands remain blocked until the VR mode leaves 0 and then re-enters
mode 0. After the three targets settle, the adapter commands a new FSM=3 OCS2
session and waits for its first fresh command frame. The gate opens immediately
only when all 18 joints in that frame are within the configured 8-degree limit
of the latest measured state. Unsafe startup frames remain blocked without
consuming the permanent runtime latch. This prevents both replaying a pre-reset
policy and accumulating a large predicted step behind a fixed settling delay.
In dry-run, reset state and logs operate but official motion messages are not
published.

Edit environment overrides before starting, for example:

```bash
export R1PRO_REAL_MOTION_ENABLED=true
export R1PRO_REAL_DRY_RUN=false
export R1PRO_COMPENSATE_BODY_TO_BASE=false
export R1PRO_MAX_JOINT_STEP_DEG=8.0
export R1PRO_RESET_TOLERANCE_DEG=2.0
export R1PRO_RESET_STABLE_DURATION_SEC=0.5
export R1PRO_RESET_TIMEOUT_SEC=15.0
export R1PRO_RESET_MAX_SPEED_DEG_S=20.0
export R1PRO_VR_TARGET_READY_DELAY_SEC=0.5
export R1PRO_OCS_REARM_SETTLE_SEC=0.0
```

The real OCS2 launcher isolates its local model description on
`/r1pro/ocs2/robot_description`. The state adapter validates that it contains
`<ros2_control>` and forwards it to
`/r1pro/real/control_robot_description` for controller-manager startup. Thus
the Orin's global `/robot_description` cannot replace the local 18-joint
metadata or win the controller-manager startup race. Controller loading and
the first FSM=3 request each include a configurable DDS discovery settling
window:

```bash
export R1PRO_OCS2_SETTLE_SECONDS=2.0
```

## Real OCS2 overlay

The real-robot path uses a module-owned `ocs2_arm_controller` overlay. Its only
behavioral change samples `node_->now()` when checking odometry freshness,
instead of comparing a callback arrival time against the earlier timestamp at
the start of a controller cycle. This prevents fresh 100 Hz odometry from
being rejected due to a small negative scheduling race. It does not change the
21D model, MPC, costs, constraints, targets, limits, or command mapping.

Build it once, and rebuild it after changing its source:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge
./scripts/build_ocs2_real_overlay.sh
```

`start_ocs2.sh` refuses to run unless this exact overlay is active. Generated
build, install, and log artifacts remain under `cache/ocs2_real_overlay/`.

## Start

Prerequisites on the robot are HDAS, `chassis_control_node`,
`localization_app_node` with `use_lidar=false`, and the VR pose publisher.

Terminal 1:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge
./scripts/start_real_bridge.sh
```

Terminal 2:

```bash
./scripts/start_ocs2.sh
```

Terminal 3 (optional):

```bash
./scripts/monitor.sh
```

Keep `R1PRO_REAL_MOTION_ENABLED=false` for the first observation-only run.
Only enable it after confirming the normalized 18D feedback and OCS2 policy.
