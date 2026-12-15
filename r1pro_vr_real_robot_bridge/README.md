# R1 Pro VR real-robot bridge

The bridge connects two three-target OCS2 profiles to R1 Pro hardware through
ROS 2. Both run on the workstation without an Isaac Sim process.

## Fixed base 18D

Use the [18D three-target profile](../fiveages_r1pro_legubiao_humble_18d_three_target_wbc/README.md)
for the torso and both arms. The grippers remain independent. Start the HDAS
upper-body interfaces, the vendor upper-body and gripper controllers and the
VR pose publisher. This mode has no odometry, localization, chassis feedback
or chassis command endpoint. It does not apply a parking brake or cancel
commands from another chassis controller. Start with a stationary base and
no other active drive source.

Run these in separate terminals from this directory. Start the bridge first.

```bash
R1PRO_REAL_DRY_RUN=true R1PRO_REAL_MOTION_ENABLED=true ./scripts/start_real_bridge_18d.sh
```

```bash
./scripts/start_ocs2_18d.sh
```

```bash
./scripts/monitor.sh
```

The bridge defaults to dry-run for 18D when `R1PRO_REAL_DRY_RUN` is unset.
With motion enabled the safety checks and command gate can reach `ACTIVE`
while dry-run suppresses all outgoing robot commands. This includes reset and
gripper commands. In a shell where a previous setup exported a value, the
explicit environment setting wins. Check the startup banner. To move hardware
after commissioning, use `R1PRO_REAL_DRY_RUN=false R1PRO_REAL_MOTION_ENABLED=true`
on the first command. Only one local bridge/controller pair can run at once.

The controller tracks left and right gripper centers and `torso_link4`
relative to the fixed base. Its state is `[torso4, left7, right7]` and its
input contains the 18 joint velocities in that order. Each session starts
from measured joints. The three pose references still contain 21 numbers.
The internal joint ports are `/r1pro/real/fixed/joint_states` and
`/r1pro/real/fixed/joint_command`. The hardware backend may also list two
gripper joints. The adapter selects the controlled joints by name. No mobile
base reference or velocity filter runs. All chassis behavior described below
applies only to 21D. The monitor detects the running bridge at startup and
prints `[REAL18D]`. Use `./scripts/monitor.sh --fixed-base` to start it first.

For an offline ROS 2 verification, stop both launchers and use an empty local
domain. This supplies synthetic upper-body feedback and VR inputs. It checks
reset at the home pose, two mode-0 sessions, pause, the restart poses and
the absence of chassis endpoints and outgoing robot motion.

```bash
(
  export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 R1PRO_REAL_DRY_RUN=true
  source scripts/source_env.sh
  python3 tests/check_fixed_loopback.py
)
```

## Mobile base 21D

```text
state = [base x, base y, base yaw, torso4, left7, right7]
input = [base vx, base vy, base wz, torso dq4, left dq7, right dq7]
```

The `teleoperation_msg_ros2/VrPose` definition is sourced read-only from the
repository-local
`/home/lixiang/PROJECT/R1PROVRTeleop/r1pro_ros_ws/install/setup.bash` by default.

## 21D data path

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
- The 21D launcher defaults to **live output** with `motion_enabled=true` and `dry_run=false`.
- The 18D launcher defaults to `motion_enabled=true` and `dry_run=true`.
- body-to-base compensation: **disabled**.
- controller/MPC rates remain 100/40 Hz.
- upper-body inter-frame command limit: **8 degrees per joint**.
- VR reset completion: every upper-body joint within **2 degrees** for
  **0.5 seconds**, with a **30 second** timeout.
- BodyTarget horizontal single-axis gate: **enabled**.

The real VR bridge preserves its validated position and orientation mappings.
Only the already-mapped BodyTarget horizontal increments pass through the same
single-axis gate validated in Isaac:

```text
window = 0.30 s
activation = 0.005 m
forward enter ratio = 1.8
lateral enter ratio = 0.8
hold ratio = 0.8
release = 0.002 m
```

Each frame may add forward/backward X or left/right Y, never both. Rejected
secondary increments are discarded rather than accumulated or replayed. Hand
targets, BodyTarget Z, and all orientations bypass this gate. Leaving mode 0,
mode-0 re-entry, and target settling reset its window and accumulated output.

If any torso or arm desired joint changes by more than this limit relative to
the last accepted frame, the complete upper-body frame is rejected, the base
command is forced to zero, and the unified safety arbiter enters the permanent
`STOPPED_LATCHED` state. The terminal prints a red `JOINT STEP SAFETY` error
containing the joint and both angles, and the OCS2 supervisor terminates its
private process group. FSM transitions and safe later frames cannot clear this
stop; recovery requires a deliberate bridge and OCS2 process restart.

Only VR `control_mode=0` may forward OCS2 commands to the robot. Mode 2 is one
of exactly two recoverable pause sources and continuously selects measured
upper-body HOLD plus zero chassis velocity. An unavailable mode during startup
waits safely; an unsupported runtime mode is a permanent safety stop.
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
of 10 degrees per second. The home posture is given in radians.

```text
torso = [0.47, -1.12, -1.24, 0.0]
left  = [0.25, 0, 0, -2.018, 0, 0, 0]
right = [0.25, 0, 0, -2.018, 0, 0, 0]
```

During reset, OCS2 commands remain blocked and chassis velocity is zero. A
high level held over several VR frames does not retrigger. After successful
completion, commands remain blocked until the VR mode leaves 0 and then
re-enters mode 0. A reset timeout is a permanent safety stop requiring manual
restart. After the three targets settle, the adapter commands a new FSM=3 OCS2
session and waits for its first fresh command frame. The gate opens immediately
only when all 18 joints in that frame are within the configured 8-degree limit
of the latest measured state. An unsafe first frame triggers the permanent safety stop. This prevents both replaying a pre-reset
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
export R1PRO_RESET_TIMEOUT_SEC=30.0
export R1PRO_RESET_MAX_SPEED_DEG_S=10.0
export R1PRO_VR_TARGET_READY_DELAY_SEC=0.5
export R1PRO_REAL_BODY_HORIZONTAL_GATE_ENABLED=true
export R1PRO_REAL_BODY_GATE_WINDOW_SEC=0.30
export R1PRO_REAL_BODY_GATE_ACTIVATION_M=0.005
export R1PRO_REAL_BODY_GATE_ENTER_RATIO=1.8
export R1PRO_REAL_BODY_GATE_LATERAL_ENTER_RATIO=0.8
export R1PRO_REAL_BODY_GATE_HOLD_RATIO=0.8
export R1PRO_REAL_BODY_GATE_RELEASE_M=0.002
export R1PRO_OCS_REARM_SETTLE_SEC=0.0
export R1PRO_BASE_RELEASE_LINEAR_MPS=0.070
export R1PRO_BASE_RELEASE_ANGULAR_RPS=0.08
export R1PRO_BASE_RELEASE_DURATION_SEC=0.10
export R1PRO_BASE_STOP_LINEAR_MPS=0.060
export R1PRO_BASE_STOP_ANGULAR_RPS=0.050
export R1PRO_BASE_STOP_DURATION_SEC=0.15
```

For a one-run comparison against the original unfiltered BodyTarget mapping:

```bash
R1PRO_REAL_BODY_HORIZONTAL_GATE_ENABLED=false \
./scripts/start_real_bridge.sh
```

The next plain invocation returns to the default enabled state. The bridge log
prints `Real BodyTarget horizontal single-axis gate enabled=True/False`.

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

## Unified OCS2 source

The real and Isaac paths use the same `ocs2_arm_controller` and
`ocs2_mobile_manipulator` packages built by the FiveAges 21D WBC project.
That project is the only owner of the model, algorithms, costs, constraints,
Wuji-style elbow-entry reference, Pink-style dynamic base reference, and their
formal parameters. This bridge owns only real-robot transport and safety.

The base reference is selected from mapped BodyTarget horizontal increments,
before optimization:

```text
STATIONARY   : hold x, y and yaw at the latest settled measured pose
FORWARD_BACK : release x; keep the previous y and yaw references
LEFT_RIGHT   : release y; keep the previous x and yaw references
```

When target intent becomes quiet and measured odometry remains below the stop
thresholds for the settle duration, the current measured pose becomes the new
stationary hold point. It is therefore not permanently tied to the mode-0
entry pose. Yaw is wrapped across `[-pi, pi]`. The MPC reads the changing cost
snapshot without taking the ROS state-machine mutex.

Dynamic base reference is enabled by default. For a temporary gate-only
comparison, disable only this OCS2 cost before starting OCS2:

```bash
export R1PRO_DYNAMIC_BASE_REFERENCE_ENABLED=false
./scripts/start_ocs2.sh
```

The generated runtime task uses `baseReference.activate=false`; the VR
BodyTarget single-axis gate, real base-command hysteresis, and safety gates
remain active. A new terminal restores the default enabled behavior.

The validated defaults are stored only in the canonical
`config/omni_mobile_humble.info`; the real bridge does not override them.

Controller logs report every transition as `STATIONARY`, `FORWARD_BACK`, or
`LEFT_RIGHT`, together with the active reference and weights.

`./scripts/monitor.sh` also prints the live upstream gate decision and both
base-command stages:

```text
[BODY_GATE] state=FORWARD_BACK direction=FORWARD step=(...) window=(...) emitted=(...)
[OCS2_BASE] raw=(vx,vy,wz)/age sent=(vx,vy,wz)/age motion=STOPPED|MOVING
```

`BODY_GATE` is published by the actual VR target gate, rather than inferred by
the monitor. `raw` is OCS2 `/cmd_vel`; `sent` is the command adapter output on
`/motion_target/target_speed_chassis` after safety gating and base hysteresis.

Build it once, and rebuild it after changing its source:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc
./scripts/build_overlay.sh
```

`start_ocs2.sh` refuses to run unless both OCS2 packages resolve to the
canonical FiveAges install directory.

## Start the 21D bridge

Prerequisites on the robot are HDAS, `chassis_control_node`,
`localization_app_node` with `use_lidar=false`, and the VR pose publisher.

Build the module-owned x86 HDAS monitoring interfaces once (and after changing
their definitions):

```bash
./scripts/build_vendor_interfaces.sh
```

The definitions are the exact `FeedbackStatus`, `FeedbackStatusDetail`, and
`MotorTemp` field layouts copied from the inspected Orin SDK. Generated files
stay under `cache/vendor_interfaces/`; ARM binaries from Orin are never loaded
on the workstation.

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

The monitor emits the existing `[REAL21D]` line plus a `[HEALTH]` line. The
health line aligns all 18 official position commands with raw HDAS feedback by
joint name and reports the largest position error, measured velocity, effort
(when supplied by HDAS), source freshness, and measured chassis twist. It also
subscribes to `feedback_status_*` and arm motor-temperature topics when a
locally compatible `hdas_msg` package is installed. If that vendor type support
is absent, monitor startup still succeeds and explicitly reports those payloads
as unavailable.

An additional `[VR]` line reports the raw HMD position/quaternion and the raw
position/RPY delta from the latest mode-0 entry anchor. `[HEALTH]` distinguishes
the raw OCS2 joint command (`ocs=`) from the official command actually sent to
the robot (`tracking=`), then compares both against HDAS motor feedback. This
makes the complete VR → target → OCS2 → command adapter → motor response chain
observable without changing the mapping or solver.

The observation-only stall heuristic prints a red `STALL_SUSPECTED` warning
only while the real command gate is ACTIVE and all three command/feedback
groups are fresh. A joint must exceed 5 degrees of following error, remain at
or below 0.02 rad/s, and satisfy both conditions continuously for 1 second.
The warning is monitor-only: it never publishes commands, changes FSM state, or
triggers HOLD. Thresholds can be overridden for one run:

```bash
export R1PRO_MONITOR_FRESHNESS_SEC=0.30
export R1PRO_STALL_ERROR_DEG=5.0
export R1PRO_STALL_VELOCITY_RAD_S=0.02
export R1PRO_STALL_DURATION_SEC=1.0
./scripts/monitor.sh
```

These defaults are deliberately diagnostic rather than a certified motor-stall
definition. Correlate warnings with HDAS status, temperature, effort/current
and `/fault_code/hdas` before using measured data to design an automatic
motion-protection policy.

### Hardware error protection and pre-fault capture

The command adapter directly subscribes to the official torso and arm
`/hdas/feedback_status_*` topics. Every nonzero vendor `error_code` is treated
as a confirmed driver fault, not as a heuristic; `BLOCKAGE_PROTECTION` code
131072 remains explicitly visible in the event. On the first event the bridge
permanently latches `HOLD:hardware_error_latched` for the process
lifetime, immediately requests OCS2 FSM=2, repeatedly sends exact-zero chassis
velocity, and commands the latest measured 18-joint position as upper-body
hold. It also publishes a transient-local
`/r1pro/real/ocs2_emergency_stop=true` request. The watchdog owned by
`start_ocs2.sh` terminates that script and its private OCS2/ros2_control process
group with SIGTERM, then uses SIGKILL after a two-second grace period if any
member remains. It does not kill localization, the real bridge, or unrelated
ROS processes. The real bridge stays alive and continues the measured-position
hold and exact-zero chassis command. No later status frame, VR mode transition,
or FSM=3 message can clear the latch; inspect and clear the physical/driver
fault, then restart both the real bridge and OCS2 deliberately.

### Unified pause and permanent-stop arbiter

All safety detectors feed exactly two reliable transient-local request topics:

```text
/r1pro/real/safety/pause_request
/r1pro/real/safety/stop_request
```

Only `left_disconnect` and `vr_mode_2` are recoverable pauses. Their matching
resume events enter `REARMING`, recapture all three targets, request a fresh
OCS2 session, and reopen forwarding only after the first safe fresh policy.
Right disconnect, exact VR pose freeze, every nonzero HDAS error, runtime
state/command staleness, unsupported runtime mode, and every joint step over
the configured 8-degree threshold enter `STOPPED_LATCHED`. The first stop
reason is immutable and only a manual process restart recovers it.

The command adapter is the sole owner of FSM/HOLD/zero-base/termination side
effects. Detectors submit reasons; they do not independently stop the robot.
Monitor-visible state is published on:

```text
/r1pro/real/safety/state
/r1pro/real/safety/reason
```

### Mode-0 disconnect-button safety controls

The disconnect buttons are edge-triggered safety controls while VR is in
mode 0; holding a button does not repeat its action:

- A `left_disconnect_pressed: false -> true` edge toggles pause and resume.
  Pause forces OCS2 to FSM 2, freezes all three targets, sends exact-zero base
  velocity, and continuously sends the latest measured torso/arm positions as
  HOLD commands. The next left rising edge requests resume: the three targets
  are re-anchored from current VR and robot poses, target settling runs again,
  and only a fresh safe OCS2 session can reopen real command forwarding.
- A `right_disconnect_pressed: false -> true` edge latches an OCS2 termination
  request through `/r1pro/real/ocs2_emergency_stop=true`. The bridge continues
  measured upper-body HOLD and zero-base output; recovery requires a deliberate
  process restart after the operator checks safety.

The target bridge receives transient-local `/r1pro/real/operator_pause` state.
Disconnect buttons no longer freeze only the corresponding hand target; the
pause/resume action is atomic for the complete 21D controller.

### Invalid VR tracking-sentinel termination

After mode-0 targets are ready (excluding an intentional operator pause), the
command adapter watches for the vendor's invalid tracking sentinel on both
controllers: zero position plus identity quaternion. Both hands must report
that exact sentinel for three consecutive frames before the bridge permanently latches
`HOLD:vr_pose_frozen:<source>`, requests FSM 2, freezes target output,
publishes measured upper-body HOLD plus exact-zero base commands, and sends the
same OCS2 process-group termination request used by hardware faults and the
right disconnect button. The red terminal message includes the frozen source
and all seven pose values. Leaving mode 0, entering operator pause, or resuming
clears only the comparison history; a triggered shutdown latch still requires
a manual process restart.

The adapter continuously keeps the preceding 10 seconds of state in memory.
At the blockage edge it writes one immutable JSONL incident file under:

```text
logs/safety/hardware_error_<UTC timestamp>.jsonl
```

The first record contains the vendor event. Remaining records contain the
pre-fault FSM/mode/gate, all 18 commanded and measured positions and errors,
raw HDAS position/velocity/effort arrays, raw OCS2 base command, and base-motion
filter state. It also records the raw HMD position/quaternion and position/RPY
increments relative to the latest mode-0 entry, the raw OCS2 18-joint command,
and the command actually sent to the robot. Change the retained duration with
`R1PRO_SAFETY_HISTORY_SEC`; this recorder performs no control action by itself.

Keep `R1PRO_REAL_MOTION_ENABLED=false` for the first observation-only run.
Only enable it after confirming the normalized 18D feedback and OCS2 policy.

The real command adapter also applies a base-motion hysteresis to the OCS2
Twist before publishing it to the W1 chassis. OCS2 continues solving against
the real odometry; only near-zero execution commands are replaced by exact
zero so tiny sign changes cannot make the three steering modules hunt between
directions. From STOPPED, motion is released only after translation exceeds
0.070 m/s or rotation exceeds 0.08 rad/s for 0.10 s. From MOVING, it returns to
STOPPED after translation remains below 0.060 m/s and rotation remains below
0.050 rad/s for 0.15 s; exact zero is sent throughout that confirmation window.
`monitor.sh` reports the raw OCS2 Twist, the command actually sent, and the
STOPPED/MOVING state. It also reports BodyTarget and `torso_link4` world-frame
roll/pitch/yaw, base odometry yaw, `link4-base` relative yaw, and
`target-link4` yaw tracking error. These fields distinguish an inverted HMD
target from an opposite torso compensation chosen by the whole-body solver.

## VR gripper toggle

The real bridge controls each gripper independently from the rising edge of
`left_gripper_close` or `right_gripper_close` in `/vr_pose`. Toggles are
accepted only in `control_mode=0`; a button held while entering mode 0 must be
released and pressed again. Feedback at or below 50 is classified as closed and
toggles to target 80, while feedback above 50 is classified as open and
toggles to target 0. There is no hysteresis or unclassified transition range.

Commands use the official `sensor_msgs/msg/JointState.position[0]` interface:

```text
/motion_target/target_position_gripper_left
/motion_target/target_position_gripper_right
```

After the first valid feedback sample, both absolute targets are published
continuously at 30 Hz so every dataset frame has a gripper action. Closed feedback
initializes target 0 and open feedback initializes target 80. A mode-0 rising edge
toggles 0/80; reaching the target ends only the in-flight transition, not the hold
publication. Leaving mode 0 cancels an unfinished transition but retains the last
hold target. On a 3-second transition timeout, the target falls back to the latest
feedback-derived stable state and continuous publication remains active.
`dry_run=true` and `motion_enabled=false` preserve all detection/status logic
but suppress the official command topics. Thresholds, targets, freshness,
rate, and timeout are configurable with the `R1PRO_GRIPPER_*` variables in
`config/real_robot.env`.
