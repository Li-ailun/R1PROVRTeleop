# Unified OCS2 Source Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the FiveAges 21D workspace the single build and source location for every OCS2 model, algorithm, cost, constraint, solver/controller behavior, and formal parameter used by both VR bridges.

**Architecture:** Merge the byte-identical verified real/simulation overlay changes into the canonical FiveAges packages, move dynamic-base configuration into the canonical task file, and make both bridge launchers source and validate the canonical install prefix. Remove bridge-local package copies and their private build paths while preserving bridge-specific transport and safety logic.

**Tech Stack:** ROS 2 Humble, ros2_control, OCS2, C++17, Eigen, CMake/ament, colcon, Bash, Python tests.

**Spec:** `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/docs/superpowers/specs/2026-09-22-unified-ocs2-source-design.md`

## Global Constraints

- Do not change the 21D state/input model, three-target tracking, existing costs, joint limits, torso guards, or bridge safety behavior.
- Preserve the exact accepted elbow-direction and dynamic base-reference behavior from the byte-identical bridge overlays.
- Preserve `bodyWorkspace`: X `[-0.20, 0.20]`, Y `[-0.25, 0.25]`, Z `[0.45, 1.20]` metres.
- Preserve the same-clock odometry freshness fix using `node_->now()`.
- No bridge may own or append OCS2 costs, constraints, dynamics, model definitions, solver policy, task policy, workspace bounds, joint limits, elbow policy, or base-reference policy.
- Do not start Isaac, launch OCS2, enable motion, or send robot commands during verification.
- Do not create a Git commit.
- Edit only the FiveAges 21D project and the two named bridge projects.

## Review Focus

- A stale bridge overlay must never shadow the canonical packages; launcher prefix checks must fail closed.
- Runtime task generation must contain exactly one `baseReference` block, not a canonical block plus an appended bridge block.
- The real bridge must retain `/r1pro/real/odom`; the simulation bridge must retain `/r1pro/odom`.
- Session entry must capture posture nominal, elbow reference, and dynamic base hold point from the same observation.
- Removing bridge package copies must not remove VR mapping, target streaming, reset, gripper, joint-step, or stall safety code.

---

### Task 1: Add canonical ownership regression test

**Files:**
- Create: `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/tests/test_unified_ocs2_source.sh`

**Interfaces:**
- Consumes: the approved source-ownership spec and current directory layout.
- Produces: a static regression gate covering canonical source, configuration, bridge prefix selection, and duplicate-source removal.

- [ ] **Step 1: Write the failing ownership test**

Create an executable Bash test that resolves the repository root and asserts:

```bash
CANON="$ROOT/fiveages_r1pro_legubiao_humble_21d_three_target_wbc"
REAL="$ROOT/r1pro_vr_real_robot_bridge"
SIM="$ROOT/r1pro_vr_isaac_target_bridge"

test -f "$CANON/ros_ws/src/ocs2_mobile_manipulator/include/ocs2_mobile_manipulator/cost/DynamicBaseReferenceCost.h"
test -f "$CANON/ros_ws/src/ocs2_mobile_manipulator/src/cost/DynamicBaseReferenceCost.cpp"
test -f "$CANON/ros_ws/src/ocs2_mobile_manipulator/test/testDynamicBaseReferenceCost.cpp"
grep -Fq 'node_->now().nanoseconds()' "$CANON/ros_ws/src/ocs2_arm_controller/src/control/CtrlComponent.cpp"
grep -Fq 'baseReference' "$CANON/config/omni_mobile_humble.info"
grep -Fq 'EXPECTED_ARM_PREFIX="$R1PRO_WBC_ROOT/ros_ws/install/ocs2_arm_controller"' "$REAL/scripts/start_ocs2.sh"
grep -Fq 'EXPECTED_MOBILE_PREFIX="$R1PRO_WBC_ROOT/ros_ws/install/ocs2_mobile_manipulator"' "$REAL/scripts/start_ocs2.sh"
grep -Fq 'EXPECTED_ARM_PREFIX="$R1PRO_WBC_BASELINE/ros_ws/install/ocs2_arm_controller"' "$SIM/scripts/start_ocs2_canonical.sh"
grep -Fq 'EXPECTED_MOBILE_PREFIX="$R1PRO_WBC_BASELINE/ros_ws/install/ocs2_mobile_manipulator"' "$SIM/scripts/start_ocs2_canonical.sh"
test ! -e "$REAL/ocs2_real_overlay/src"
test ! -e "$SIM/ocs2_sim_overlay/src"
! rg -q 'build_ocs2_(real|sim)_overlay|cache/ocs2_(real|sim)_overlay/install' \
  "$REAL/scripts" "$SIM/scripts" "$REAL/README.md" "$SIM/README.md"
! rg -q 'stateCostPtr|softConstraintPtr|equalityConstraintPtr|QuadraticInputCost|ElbowDirection|DynamicBaseReferenceCost' \
  "$REAL/src" "$REAL/scripts" "$SIM/scripts"
```

Also parse the canonical `bodyWorkspace` and `baseReference` blocks and assert all frozen numeric values from the spec.

- [ ] **Step 2: Run the test and verify RED**

Run:

```bash
bash fiveages_r1pro_legubiao_humble_21d_three_target_wbc/tests/test_unified_ocs2_source.sh
```

Expected: FAIL because dynamic base-reference files are absent from the canonical package and both bridges still own overlays.

---

### Task 2: Merge the verified controller algorithms into FiveAges

**Files:**
- Create: `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/src/ocs2_mobile_manipulator/include/ocs2_mobile_manipulator/cost/DynamicBaseReferenceCost.h`
- Create: `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/src/ocs2_mobile_manipulator/src/cost/DynamicBaseReferenceCost.cpp`
- Create: `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/src/ocs2_mobile_manipulator/test/testDynamicBaseReferenceCost.cpp`
- Modify: `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/src/ocs2_mobile_manipulator/CMakeLists.txt`
- Modify: `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/src/ocs2_mobile_manipulator/include/ocs2_mobile_manipulator/MobileManipulatorInterface.h`
- Modify: `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/src/ocs2_mobile_manipulator/src/MobileManipulatorInterface.cpp`
- Modify: `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/src/ocs2_arm_controller/include/ocs2_arm_controller/control/CtrlComponent.h`
- Modify: `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/src/ocs2_arm_controller/src/control/CtrlComponent.cpp`

**Interfaces:**
- Consumes: the byte-identical accepted source under either bridge overlay.
- Produces: canonical `DynamicBaseReference`, `DynamicBaseReferenceCost`, `MobileManipulatorInterface::getDynamicBaseReference()`, BodyTarget intent updates, measured-base updates, and session initialization.

- [ ] **Step 1: Add focused RED source checks**

Extend the ownership test to require exactly one call each to:

```text
updateBodyTargetIntent
updateMeasuredBase
captureElbowDirectionReference
DynamicBaseReference::initialize
```

Require the freshness expression `check_ns - arrival_ns`, reject
`time.nanoseconds() - arrival_ns`, require visualizer body frame
`torso_link4`, and reject the duplicate `body_current_pose_publisher_`.

- [ ] **Step 2: Verify the focused checks fail**

Run the ownership test. Expected: FAIL on the missing canonical dynamic-base integration and old freshness expression.

- [ ] **Step 3: Merge the accepted implementation exactly**

Use the real overlay as the audited copy source because it is byte-identical
to the simulation overlay. Apply the five recorded diffs and add the three
new dynamic-base files. Do not copy package configuration, launch files, or
unrelated code.

The canonical CMake target must add:

```cmake
src/cost/DynamicBaseReferenceCost.cpp
```

and under `BUILD_TESTING`:

```cmake
ament_add_gtest(${PROJECT_NAME}_dynamic_base_reference_test
  test/testDynamicBaseReferenceCost.cpp)
target_link_libraries(${PROJECT_NAME}_dynamic_base_reference_test ${PROJECT_NAME})
```

- [ ] **Step 4: Verify static integration GREEN**

Run the ownership test. Expected: it advances past canonical source checks and fails only on configuration/bridge ownership steps not yet implemented.

- [ ] **Step 5: Verify the copied implementation has no drift**

Diff each of the eight migrated canonical files against the accepted overlay counterparts. Expected: no output for those files.

---

### Task 3: Make the canonical task file own dynamic-base configuration

**Files:**
- Modify: `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/config/omni_mobile_humble.info`
- Modify: `r1pro_vr_real_robot_bridge/scripts/start_ocs2.sh`
- Replace: `r1pro_vr_isaac_target_bridge/scripts/start_ocs2_sim_overlay.sh` with `scripts/start_ocs2_canonical.sh`
- Modify: `r1pro_vr_real_robot_bridge/config/real_robot.env`
- Modify: `r1pro_vr_isaac_target_bridge/config/bridge.env`

**Interfaces:**
- Consumes: `MobileManipulatorInterface` keys under `baseReference.*`.
- Produces: one canonical configuration block consumed unchanged by both runtime task generators.

- [ ] **Step 1: Add RED configuration assertions**

Extend the ownership test to require exactly one canonical `baseReference`
block and all values specified in the design. Require both bridge launchers to
have no `cat >>...baseReference` operation.

- [ ] **Step 2: Verify RED**

Run the ownership test. Expected: FAIL because both launchers append the block and the canonical task file does not contain it.

- [ ] **Step 3: Add the canonical block**

Add this policy to `omni_mobile_humble.info` without changing elbow or workspace configuration:

```text
baseReference
{
  activate true
  stationaryWeights  { (0,0) 2.0 (1,0) 8.0 (2,0) 8.0 }
  forwardBackWeights { (0,0) 0.0 (1,0) 8.0 (2,0) 8.0 }
  leftRightWeights   { (0,0) 2.0 (1,0) 0.0 (2,0) 8.0 }
  intentWindowSec        0.30
  intentEnterThreshold   0.010
  intentReleaseThreshold 0.004
  stopLinearVelocity     0.025
  stopAngularVelocity    0.035
  stopSettleTime         0.30
}
```

Write each Eigen vector using the existing multiline `.info` syntax.

- [ ] **Step 4: Remove bridge-owned policy generation**

Keep the existing `sed` operation that changes only `recompileLibraries` and
the real bridge's odom-topic profile rewrite. Delete the heredocs that append
`baseReference`. Remove only the now-unused `R1PRO_BASE_REFERENCE_*` entries
from both bridge environment files.

- [ ] **Step 5: Verify GREEN configuration ownership**

Run the ownership test plus `bash -n` on both launchers. Generate runtime task
files without launching ROS and assert each contains exactly one
`baseReference` block and the frozen workspace bounds.

---

### Task 4: Make both bridges load only the canonical install

**Files:**
- Modify: `r1pro_vr_real_robot_bridge/scripts/source_env.sh`
- Modify: `r1pro_vr_real_robot_bridge/scripts/start_ocs2.sh`
- Create: `r1pro_vr_isaac_target_bridge/scripts/start_ocs2_canonical.sh`
- Remove: `r1pro_vr_isaac_target_bridge/scripts/start_ocs2_sim_overlay.sh`
- Modify: `r1pro_vr_isaac_target_bridge/scripts/start_ocs2.sh` only if comments or error text still imply private overlay ownership.
- Modify: `r1pro_vr_real_robot_bridge/tests/test_source_env.sh`
- Replace: `r1pro_vr_real_robot_bridge/tests/test_ocs2_real_overlay.sh` with `tests/test_canonical_ocs2_source.sh`
- Replace: `r1pro_vr_isaac_target_bridge/tests/test_dynamic_base_reference_overlay.sh` with `tests/test_canonical_ocs2_source.sh`

**Interfaces:**
- Consumes: canonical isolated package prefixes under `fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/install`.
- Produces: fail-closed startup selection for both packages in both bridges.

- [ ] **Step 1: Write RED launcher tests**

The real test must require the two isolated prefixes:

```bash
EXPECTED_ARM_PREFIX="$R1PRO_WBC_ROOT/ros_ws/install/ocs2_arm_controller"
EXPECTED_MOBILE_PREFIX="$R1PRO_WBC_ROOT/ros_ws/install/ocs2_mobile_manipulator"
```

The simulation test must require:

```bash
EXPECTED_ARM_PREFIX="$R1PRO_WBC_BASELINE/ros_ws/install/ocs2_arm_controller"
EXPECTED_MOBILE_PREFIX="$R1PRO_WBC_BASELINE/ros_ws/install/ocs2_mobile_manipulator"
```

Both tests require checks for `ocs2_arm_controller` and
`ocs2_mobile_manipulator`, and reject any source of a private overlay install.

- [ ] **Step 2: Verify RED**

Run both tests. Expected: FAIL because source/start scripts still select bridge-local overlays.

- [ ] **Step 3: Remove private overlay sourcing**

Delete `R1PRO_OCS2_REAL_OVERLAY_INSTALL` setup from real `source_env.sh` and
replace the simulation private-overlay launcher with `start_ocs2_canonical.sh`.
Keep ROS, vendor-interface, 18D underlay, and canonical FiveAges setup order.

- [ ] **Step 4: Add canonical library and prefix guards**

Before ROS graph checks, each launcher verifies canonical setup and library
artifacts exist, queries both package prefixes, compares them to the canonical
install directory, prints the selected canonical prefix, and exits nonzero on
any mismatch. Error text instructs the operator to run:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc
./scripts/build_overlay.sh
```

- [ ] **Step 5: Verify launcher tests GREEN**

Run the real source-env test, both canonical-source tests, and `bash -n` over
all modified shell scripts. Expected: PASS without launching ROS nodes.

---

### Task 5: Remove duplicate bridge OCS2 sources and update documentation

**Files:**
- Remove: `r1pro_vr_real_robot_bridge/ocs2_real_overlay/`
- Remove: `r1pro_vr_isaac_target_bridge/ocs2_sim_overlay/`
- Remove: `r1pro_vr_real_robot_bridge/scripts/build_ocs2_real_overlay.sh`
- Remove: `r1pro_vr_isaac_target_bridge/scripts/build_ocs2_sim_overlay.sh`
- Remove: obsolete overlay-named tests replaced in Task 4.
- Modify: `r1pro_vr_real_robot_bridge/README.md`
- Modify: `r1pro_vr_isaac_target_bridge/README.md`
- Modify: `.gitignore` files only where they name private overlay build paths.

**Interfaces:**
- Consumes: canonical build/start instructions from Task 4.
- Produces: a repository with no competing OCS2 algorithm source.

- [ ] **Step 1: Back up deletion targets recoverably**

Create a timestamped archive under `/tmp` containing both bridge overlay source
trees and build scripts. Record its path in the command output. Do not use
`rm -rf`.

- [ ] **Step 2: Remove only the audited duplicate paths**

Delete the two bridge overlay source trees and the two private build scripts.
Do not delete bridge `cache`, Python transport, adapter, safety, mapping, or
monitor code.

- [ ] **Step 3: Rewrite bridge documentation**

Document the canonical FiveAges build command, single-source ownership,
package-prefix startup guard, and the division between shared controller logic
and bridge-specific adaptation. Remove every instruction to build a private
bridge overlay.

- [ ] **Step 4: Verify duplicate ownership is gone**

Run:

```bash
find r1pro_vr_real_robot_bridge r1pro_vr_isaac_target_bridge \
  -path '*/cache' -prune -o \
  -type d \( -name ocs2_arm_controller -o -name ocs2_mobile_manipulator \) -print
```

Expected: no output. Run the ownership and bridge canonical-source tests. Expected: PASS.

---

### Task 6: Build and verify the canonical implementation

**Files:**
- No additional production files expected.

**Interfaces:**
- Consumes: canonical source/configuration and bridge launch selection.
- Produces: verified canonical install used by both bridges.

- [ ] **Step 1: Run static and syntax verification**

Run:

```bash
git diff --check
bash -n fiveages_r1pro_legubiao_humble_21d_three_target_wbc/scripts/build_overlay.sh
bash -n r1pro_vr_real_robot_bridge/scripts/*.sh
bash -n r1pro_vr_isaac_target_bridge/scripts/*.sh
```

Expected: all exit zero.

- [ ] **Step 2: Build canonical packages with tests enabled**

Use an explicit `colcon build` equivalent to the canonical build script but
with `-DBUILD_TESTING=ON`, selecting `ocs2_mobile_manipulator` and
`ocs2_arm_controller` as required by dependency order. Expected: build exit zero.

- [ ] **Step 3: Run canonical C++ tests**

Run `colcon test` for `ocs2_mobile_manipulator`, followed by
`colcon test-result --verbose`. Expected: elbow and dynamic-base tests pass
with zero failures.

- [ ] **Step 4: Run both bridge suites**

Run all bridge shell tests and Python unit tests using their established
commands. Expected: zero failures. If an unrelated pre-existing failure is
encountered, record its exact name and output rather than concealing it.

- [ ] **Step 5: Verify package resolution in each bridge environment**

In separate clean Bash processes, source each bridge environment and run:

```bash
ros2 pkg prefix ocs2_arm_controller
ros2 pkg prefix ocs2_mobile_manipulator
```

Expected for the arm queries:

```text
/home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc/ros_ws/install/ocs2_arm_controller
```

Expected for the mobile-manipulator queries is the same path ending in
`install/ocs2_mobile_manipulator`.

- [ ] **Step 6: Final scope audit**

Run `git status --short`, targeted diffs for all three projects, the ownership
test, and searches for private overlay references. Confirm:

- no source exists in either bridge for the two OCS2 packages;
- all OCS2 algorithms, costs, constraints, models, solver policy, and formal
  task parameters resolve exclusively to the FiveAges source/configuration;
- no algorithm/configuration drift exists between simulation and real paths;
- no collision baseline or unrelated WBC project was modified;
- no Git commit was created;
- no GUI, controller launch, or robot-motion command ran.
