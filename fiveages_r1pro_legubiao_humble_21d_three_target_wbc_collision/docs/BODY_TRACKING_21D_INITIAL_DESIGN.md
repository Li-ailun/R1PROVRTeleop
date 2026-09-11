# R1 Pro 21D BODY_TRACKING initial design

## Scope

This design adds a third explicit Cartesian task to the existing 21D OCS2
problem:

```text
left_gripper_center SE(3)
right_gripper_center SE(3)
torso_link4 SE(3)
        -> one 21D OCS2 problem
        -> planar base 3 + torso 4 + arms 14
```

The frozen `fiveages_r1pro_legubiao_humble_mobile_base_constraints` directory
remains the BODY_VERTICAL baseline. All implementation work belongs to this
`_constraints_next` directory.

The first implementation does not add RBY1 torso coupling, COM constraints,
HQP priorities, or a new posture nominal. Those are later redundancy-policy
experiments and must not obscure validation of the third task.

## Upstream functionality that must be reused

The checked-out FiveAges `PoseBasedReferenceManager` already implements:

- a 21-element reference state `[left7, right7, body7]`;
- `body_target`, `body_target/stamped`, and `body_target/relative`;
- `body_current_target` publication;
- two- or three-pose `dual_target/stamped` paths;
- synchronized interpolation of left, right, and body targets.

The controller must enable these existing paths through
`Ocs2ReferenceTargetContext`:

```cpp
reference_target_state_dim = 21;
body_pose_from_current_state = true;
body_target_enabled = true;
```

No second reference manager or duplicate body subscriber should be created.

## Reference layout and convention

All three poses use geometry-message quaternion order:

```text
0..6    left  = [x, y, z, qx, qy, qz, qw]
7..13   right = [x, y, z, qx, qy, qz, qw]
14..20  body  = [x, y, z, qx, qy, qz, qw]
```

External targets are expressed in `base_link`. A non-`base_link`
`PoseStamped` is transformed by the existing TF path before entering the
reference vector.

A body target fixed in `base_link` follows the mobile base in the world. It is
therefore a robot-relative body target, not a world-fixed target.

## OCS2 task

Add an independent six-residual soft task for `torso_link4`:

```text
e_body = [p_torso(q) - p_body_ref,
          orientation_error(R_torso(q), R_body_ref)]
```

The task uses `PinocchioEndEffectorKinematics` with the single frame ID
`torso_link4`. Its target interpolation reads indices `[14:21]` from the shared
`TargetTrajectories`.

It should be a separate `BodyPoseConstraint` rather than extending the current
dual-arm `EndEffectorConstraint` to a synthetic three-end-effector mode. This
keeps the proven 12D arm constraint and its 14D parsing unchanged.

Configuration should expose independent body weights:

```ini
bodyTracking
{
  activate       true
  bodyLinkName   "torso_link4"
  muPosition     1.0
  muOrientation  1.0
}
```

Initial weights are deliberately conservative. They are tuned only after
reference/mode correctness is demonstrated.

## Mode semantics

Two runtime body modes are required:

```text
BODY_VERTICAL:
  arm task             ON
  body pose task        OFF
  bodyRelative upright  ON

BODY_TRACKING:
  arm task             ON
  body pose task        ON
  bodyRelative upright  OFF
```

Joint limits, input/velocity costs, the existing 21D dynamics, and other
non-conflicting safety constraints remain active in both modes.

The implementation must not remove a cost object from the OCS2 problem at
runtime. Both constraints remain constructed, and a shared atomic/synchronized
mode schedule controls their activation. Every cloned constraint must observe
the same mode source.

For FiveAges compatibility, the public mode interface should ultimately accept
the upstream `/mode_command` semantics and publish the corresponding WBC body
state. A temporary numeric test endpoint is acceptable only as an internal
bring-up tool and must not become the final protocol.

## Deterministic entry and no-jump behavior

When OCS2 is reset or BODY_TRACKING is entered:

1. Read the measured 21D state used by the controller observation.
2. Compute the current left, right, and `torso_link4` poses using the same
   Pinocchio model used by OCS2.
3. Store all three poses in `PoseBasedReferenceManager`.
4. Build one 21D target at a single observation timestamp.
5. Only then activate `BODY_TRACKING`.

This makes the first body residual zero and prevents a jump to identity or an
old body target.

When returning to BODY_VERTICAL, its upright target must be captured or ramped
from the transition state. A discontinuous switch from an inclined tracked pose
to a reference pitch of zero is not allowed.

## Target synchronization

For interactive validation, the Isaac side exposes three 6D gizmos:

```text
LeftTarget  -> left pose
RightTarget -> right pose
BodyTarget  -> torso_link4 pose
```

The bridge maintains a complete cached triplet. Changing any gizmo publishes
one three-pose `nav_msgs/Path` on `dual_target/stamped`, with a common timestamp
and frame. This avoids three sequential references reaching the MPC in
different cycles.

The existing two-target interface remains valid in BODY_VERTICAL. In
BODY_TRACKING, the bridge must not enable motion until all three gizmos have
been initialized from measured poses.

## Minimal code surface

Expected implementation areas are:

1. `ocs2_mobile_manipulator`
   - new `BodyPoseConstraint` header/source;
   - task construction and configuration in `MobileManipulatorInterface`;
   - shared body-mode activation object.
2. `ocs2_arm_controller`
   - enable the existing 21D/body settings in `Ocs2ReferenceTargetContext`;
   - compute and cache measured `torso_link4` pose at reset;
   - receive/translate FiveAges-compatible body mode commands.
3. Isaac target bridge
   - create `BodyTarget` 6D gizmo;
   - publish synchronized three-pose paths;
   - display body target and measured body pose separately.
4. Test/monitor scripts
   - report body mode and body position/orientation error;
   - preserve per-group participation reporting.

## Validation gates

### Gate 1: regression

In BODY_VERTICAL with no body target interaction, results must match the frozen
`_constraints` baseline within numerical tolerance.

### Gate 2: zero-error entry

Entering BODY_TRACKING without moving BodyTarget must not create a visible
motion or a nonzero initial body error.

### Gate 3: isolated body task

Move only BodyTarget while holding both hand targets fixed. The measured
`torso_link4` pose must converge, and the monitor must show participation from
the 21D solution rather than a separate joint command path.

### Gate 4: simultaneous three-target tracking

Move all three targets. Position and orientation errors for left, right, and
body must all converge while the controller remains in OCS2.

### Gate 5: mode conflict

In BODY_TRACKING, logs and numerical residuals must prove that the fixed
upright orientation objective is inactive. In BODY_VERTICAL, the dynamic body
pose task must be inactive.

## Known missing upstream component

The public source references
`ocs2_wheel_humanoid/SwitchedHumanoidReferenceManager`, but that package is not
present in the current checkout. The generic 21D pose assembly and body target
subscriptions are present. Therefore the missing switched-mode behavior must
be reproduced locally at the activation boundary without pretending that the
unavailable package has been recovered.
