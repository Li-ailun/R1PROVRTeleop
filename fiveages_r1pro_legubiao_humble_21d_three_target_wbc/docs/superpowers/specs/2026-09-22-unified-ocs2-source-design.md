# Unified OCS2 Source Design

## Objective

Make `fiveages_r1pro_legubiao_humble_21d_three_target_wbc` the only source
of truth for the complete 21D OCS2 controller: model definition, dynamics,
costs, constraints, solver/controller behavior, validated Wuji-style
elbow-direction hold, Pink-style dynamic base-reference hold, and their
formal parameters. Both the Isaac VR bridge and the real-robot VR bridge must
load the packages built by this project and must not maintain, generate, or
build private OCS2 algorithms, constraints, costs, or package copies.

The migration must preserve the behavior that was accepted in simulation and
on the real robot. It is an ownership and build-path migration, not a controller
redesign.

## Scope and invariants

The following behavior is frozen:

- State remains 21D: `[base x, base y, base yaw, torso(4), left arm(7), right arm(7)]`.
- Input remains 21D: `[base vx, base vy, base wz, torso dq(4), left dq(7), right dq(7)]`.
- Three-target tracking, costs, joint limits, torso safety guards, and reset semantics do not change.
- Elbow-direction hold continues to capture the current measured 21D pose on every fresh OCS2 session.
- Dynamic base-reference hold continues to capture the current base pose on session entry and to use the validated `STATIONARY`, `FORWARD_BACK`, and `LEFT_RIGHT` modes.
- Dynamic base intent consumes the already gated BodyTarget X/Y increments; it does not introduce a second X/Y direction classifier.
- `torso_link4` workspace remains relative to `base_link` with:
  - X `[-0.20, 0.20] m`
  - Y `[-0.25, 0.25] m`
  - Z `[0.45, 1.20] m`
- The odometry freshness check uses `node_->now()` at the instant of checking, so callback arrival time and freshness time share the same clock and ordering.
- No Git commit is made as part of this migration.

## Source ownership

The canonical packages are:

```text
fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/src/
├── ocs2_arm_controller
└── ocs2_mobile_manipulator
```

They own all controller and optimization behavior:

- `ElbowDirectionCost` and its entry reference;
- `DynamicBaseReferenceCost` and its state machine;
- session-entry reference capture;
- BodyTarget intent subscription used by the base-reference state machine;
- base odometry freshness handling;
- configuration parsing and unit tests.

The bridge projects own only transport and platform adaptation:

```text
r1pro_vr_isaac_target_bridge
├── VR/Isaac target mapping
├── BodyTarget horizontal gate
├── Isaac state and command transport
└── simulation-specific startup orchestration

r1pro_vr_real_robot_bridge
├── real feedback/state adaptation
├── real command adaptation
├── reset, joint-step, stall, and mode safety
├── gripper control
└── real-specific startup orchestration
```

Neither bridge may contain source copies of `ocs2_arm_controller` or
`ocs2_mobile_manipulator` after migration. Neither bridge may append or
override optimization costs, constraints, state/input definitions, solver
settings, workspace bounds, joint limits, elbow policy, or base-reference
policy. A bridge may generate a disposable runtime copy of the canonical task
file only to select runtime artifacts such as CppAD recompilation and, for the
real bridge, to select its odometry transport topic in the robot profile.

## Canonical controller implementation

The canonical FiveAges source receives the exact implementation currently
shared by the two validated bridge overlays. The real and simulation overlay
trees are byte-identical, so the migration has one accepted source.

The controller integration includes:

1. A `/body_target` `geometry_msgs/msg/Pose` subscription only when dynamic
   base reference is enabled.
2. Consecutive finite BodyTarget X/Y samples converted to delta intent.
3. Measured base pose and twist updates from odometry.
4. Dynamic reference initialization together with posture nominal and elbow
   reference initialization when entering a fresh OCS2 session.
5. Freshness age computed from `node_->now()` and the callback arrival time.

The optimizer includes `DynamicBaseReferenceCost` as a state cost only when
`baseReference.activate=true`. Non-mobile models reject this option rather
than silently accepting an invalid state layout.

## Canonical configuration

`config/omni_mobile_humble.info` owns both elbow and base-reference settings.
The base-reference values are frozen to the validated settings:

```text
baseReference.activate                         true
baseReference.stationaryWeights                [2.0, 8.0, 8.0]
baseReference.forwardBackWeights               [0.0, 8.0, 8.0]
baseReference.leftRightWeights                 [2.0, 0.0, 8.0]
baseReference.intentWindowSec                  0.30
baseReference.intentEnterThreshold             0.010
baseReference.intentReleaseThreshold           0.004
baseReference.stopLinearVelocity               0.025
baseReference.stopAngularVelocity              0.035
baseReference.stopSettleTime                    0.30
```

Bridge launchers copy the canonical task file into their runtime locations
only to change runtime-only fields such as CppAD recompilation. They do not
append or override elbow, base-reference, or workspace policy.

## Build and runtime selection

The FiveAges workspace is built once with `scripts/build_overlay.sh`. It uses
colcon isolated install spaces, so the sole accepted prefixes are:

```text
fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/install/ocs2_arm_controller
fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/install/ocs2_mobile_manipulator
```

Each bridge startup script sources this install space and checks both:

```text
ros2 pkg prefix ocs2_arm_controller
ros2 pkg prefix ocs2_mobile_manipulator
```

Both must resolve to the canonical FiveAges install prefix. A missing build or
different prefix is a hard startup error; no launcher silently falls back to
an old bridge overlay or system package.

The bridge-local overlay build scripts and bridge-local OCS2 source trees are
removed. Cache directories are not treated as source and are not required for
correct startup.

## Tests and migration safety

Tests for controller algorithms move with the algorithms:

- elbow-direction cost/reference tests remain in the canonical mobile package;
- dynamic base-reference state-machine and cost tests move into the canonical
  mobile package;
- controller source checks cover session-entry capture and same-clock odometry
  freshness;
- launcher tests prove both bridges reject a non-canonical package prefix;
- launcher tests prove neither bridge references its former private overlay;
- configuration tests prove the canonical task file contains the accepted
  elbow, base-reference, and workspace values.

Verification consists of:

1. RED checks showing the canonical source initially lacks dynamic base
   reference and bridge launchers still require private overlays.
2. Building the canonical workspace.
3. Running canonical C++ unit tests.
4. Running both bridge test suites and shell syntax checks.
5. Sourcing each bridge environment and confirming both ROS package prefixes.
6. Confirming no algorithm source remains below either bridge.
7. Reviewing Git diff/status and confirming no unrelated WBC, cost, or
   constraint files changed.

No Isaac GUI or real-robot motion is started during automated verification.

## Failure behavior and rollback boundary

- Build failure leaves existing installed artifacts untouched until a
  successful canonical build replaces them.
- Startup fails closed if the canonical packages cannot be resolved.
- Runtime configuration remains generated under each existing cache/runtime
  directory; these files are disposable artifacts, not configuration sources.
- Git history and the user's external backups remain the rollback mechanism;
  duplicate live source trees are not retained inside the bridges.

## Completion criteria

The migration is complete only when:

- FiveAges contains and builds both accepted hold mechanisms;
- its task configuration contains all accepted parameters;
- both bridge launch paths resolve both OCS2 packages to FiveAges;
- bridge-local OCS2 source and build paths no longer exist or appear in active
  scripts/documentation;
- searches of both bridges find no private OCS2 cost, constraint, dynamics,
  model, solver, or task-policy implementation;
- canonical and bridge tests pass;
- no motion-enabled process was started;
- no Git commit was created.
