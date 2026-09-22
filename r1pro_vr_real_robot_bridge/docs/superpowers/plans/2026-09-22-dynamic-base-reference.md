# Dynamic Base Reference Cost Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a Pink-inspired, motion-state-driven base reference cost to the real-robot OCS2 overlay without changing the baseline WBC or simulation bridge.

**Architecture:** A real-overlay copy of `ocs2_mobile_manipulator` owns a dynamic state cost and thread-safe reference. The real controller derives movement intent from BodyTarget increments, confirms stops with odometry twist, and updates the shared reference and axis weights.

**Tech Stack:** ROS 2 Humble, OCS2 C++, Eigen, Boost property tree, colcon, Bash and Python/shell regression tests.

**Spec:** `docs/superpowers/specs/2026-09-22-dynamic-base-reference-design.md`

## Global Constraints

- Modify only `/home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge`.
- Do not modify baseline WBC, collision WBC, Isaac bridge, 21D definitions, constraints, Wuji behavior, or VR mappings.
- Do not perform a Git commit.
- Do not start motion-enabled real-robot control.
- Keep the feature configurable and disabled outside the real runtime task file.

---

### Task 1: Pure dynamic-reference state machine

**Files:**
- Create: `ocs2_real_overlay/src/ocs2_mobile_manipulator/include/ocs2_mobile_manipulator/cost/DynamicBaseReference.h`
- Create: `ocs2_real_overlay/src/ocs2_mobile_manipulator/src/cost/DynamicBaseReference.cpp`
- Create: `ocs2_real_overlay/src/ocs2_mobile_manipulator/test/testDynamicBaseReference.cpp`

**Interfaces:**
- Produces: `BaseMotionState`, `DynamicBaseReferenceConfig`, `DynamicBaseReferenceSnapshot`, and `DynamicBaseReference::update(target_xy, measured_pose, measured_twist, time)`.

- [ ] Copy the baseline `ocs2_mobile_manipulator` package into the real overlay without editing the source package.
- [ ] Add failing tests for stationary capture, X-only release, Y-only release, hysteresis, settle delay, and yaw wrapping.
- [ ] Run the focused C++ tests and confirm failure before implementation.
- [ ] Implement the minimum thread-safe state machine and run the tests to pass.

### Task 2: Dynamic OCS2 state cost

**Files:**
- Create: `ocs2_real_overlay/src/ocs2_mobile_manipulator/include/ocs2_mobile_manipulator/cost/DynamicBaseReferenceCost.h`
- Create: `ocs2_real_overlay/src/ocs2_mobile_manipulator/src/cost/DynamicBaseReferenceCost.cpp`
- Modify: `ocs2_real_overlay/src/ocs2_mobile_manipulator/src/MobileManipulatorInterface.cpp`
- Modify: `ocs2_real_overlay/src/ocs2_mobile_manipulator/include/ocs2_mobile_manipulator/MobileManipulatorInterface.h`
- Test: `ocs2_real_overlay/src/ocs2_mobile_manipulator/test/testDynamicBaseReferenceCost.cpp`

**Interfaces:**
- Consumes: immutable snapshots from `DynamicBaseReference`.
- Produces: an OCS2 state cost over state indices `0,1,2` with wrapped yaw error.

- [ ] Add failing value/gradient tests for stationary and released-axis weights.
- [ ] Implement the cost and register it only when `baseReference.activate=true`.
- [ ] Load and validate all `baseReference` configuration values.
- [ ] Run focused tests and verify legacy cost construction remains unchanged when disabled.

### Task 3: Controller intent and odometry wiring

**Files:**
- Modify: `ocs2_real_overlay/src/ocs2_arm_controller/include/ocs2_arm_controller/control/CtrlComponent.h`
- Modify: `ocs2_real_overlay/src/ocs2_arm_controller/src/control/CtrlComponent.cpp`
- Test: `tests/test_dynamic_base_reference_wiring.sh`

**Interfaces:**
- Consumes: `/body_target`, latest base odometry pose/twist, and node time.
- Produces: updates to `MobileManipulatorInterface::getDynamicBaseReference()` and transition logs.

- [ ] Add a failing wiring test for BodyTarget delta input, odometry stop confirmation, and reference update calls.
- [ ] Record the previous BodyTarget position and feed target increments to the state machine.
- [ ] Freeze/reset only for controller safety lifecycle; do not use mode transitions for routine hold-point capture.
- [ ] Add throttled transition/reference/settle logs and pass the wiring test.

### Task 4: Real-only runtime configuration and overlay ownership

**Files:**
- Modify: `scripts/build_ocs2_real_overlay.sh`
- Modify: `scripts/source_env.sh`
- Modify: `scripts/start_ocs2.sh`
- Modify: `config/real_robot.env`
- Modify: `tests/test_ocs2_real_overlay.sh`

**Interfaces:**
- Produces: both overlay packages in `cache/ocs2_real_overlay/install` and a runtime task file with `baseReference.activate=true`.

- [ ] Extend the failing overlay test to require both package prefixes and libraries from this module.
- [ ] Build `ocs2_mobile_manipulator` before `ocs2_arm_controller` in the same merged overlay.
- [ ] Inject validated real-only `baseReference` settings into `cache/runtime/omni_mobile_humble.info`.
- [ ] Make startup fail closed if either package resolves to the baseline installation.
- [ ] Run shell syntax and overlay wiring tests.

### Task 5: Monitoring, documentation and full verification

**Files:**
- Modify: `src/r1pro_real_bridge/monitor.py`
- Modify: `README.md`
- Modify: `tests/test_monitor_health_wiring.sh`

**Interfaces:**
- Consumes: base-reference diagnostic state/log data.
- Produces: operator-visible state, reference, active weights, intent and settle status.

- [ ] Add a failing monitor wiring test for the new diagnostic fields.
- [ ] Display the base-reference state without changing any safety decision.
- [ ] Document behavior, parameters, dry-run procedure and rollback flag.
- [ ] Run Python syntax checks, Bash syntax checks, all unit/shell tests, overlay build, `git diff --check`, and `git status`.
- [ ] Confirm baseline WBC and Isaac bridge have no modifications and do not run motion-enabled control.
