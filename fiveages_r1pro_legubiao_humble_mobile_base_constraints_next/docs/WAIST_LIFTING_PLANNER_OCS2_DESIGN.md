# FiveAges WaistLiftingPlaner integration into the 21D omni OCS2 controller

## Implementation status

The first implementation is complete. The waist reference starts inactive and
is enabled only after an explicit `[x,z,phi]` command. The existing sphere and
mobile-base behavior is therefore unchanged before the first command.

```text
/ocs2_arm_controller/waist_reference  [x,z,phi]
        -> unmodified FiveAges WaistLiftingPlaner
        -> q1_ref, q2_ref, q3_ref
        -> 21D OCS2 soft WaistReferenceCost
```

The adapter calls the original planner's FK, two-branch IK, nearest-solution
selection, joint-limit filtering, and unreachable-target clipping. No base
target, base preference, or base-first rule was added.

For the first conservative test, start Isaac and the 21D controller normally,
wait for FSM=3 and a stable robot, then run:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/send_waist_reference.sh 0.10 0.65 0.0
```

The arguments are absolute waist endpoint `x` (m), `z` (m), and `phi` (rad).
The controller log reports the requested pose, accepted/clipped pose, and the
three generated joint references.

## Scope

This design reuses FiveAges waist semantics without adding a base preference,
base comfort target, reach threshold, or base-first state machine. The 21D
optimizer remains the sole command source for base, torso and arm joints.

The first implementation must not infer a waist command from the two hand
targets. FiveAges `WaistLiftingPlaner` accepts an explicit waist endpoint target
`(x, z, phi)`; it does not contain a hand-target-to-waist policy.

## Verified upstream behavior

For a three-joint waist, FiveAges uses:

```text
x   = l1*sin(q1) + l2*sin(q1 + q2)
z   = l1*cos(q1) + l2*cos(q1 + q2)
phi = q1 + q2 + q3
```

after applying `waist_rotation_direction` and `waist_angle_offset`. Its IK:

1. computes the two planar two-link branches;
2. derives `q3` from the requested `phi`;
3. rejects solutions outside the three joint limits;
4. chooses the solution closest to the current three-joint configuration;
5. clips an unreachable requested endpoint along the requested motion.

The R1 Pro defaults declared by FiveAges are:

```text
waist_lifting_type       = three_joint
waist_l1                 = 0.322
waist_l2                 = 0.355
waist_rotation_direction = [1.0, 1.0, 1.0]
waist_angle_offset       = [0.0, 0.0, 0.0]
```

These values remain configuration, not compiled constants.

## Existing 21D gap

The current mobile overlay state is:

```text
[base_x, base_y, base_yaw, torso_joint1..4, left_joint1..7, right_joint1..7]
```

but its `Ocs2ReferenceTargetContext` remains in the dual-arm 14D target mode.
Only left and right Cartesian targets are assembled. FiveAges already defines a
21D Cartesian reference layout:

```text
[left_pose(7), right_pose(7), body_pose(7)]
```

The mobile overlay has not enabled that body block.

## Selected architecture

```text
explicit FiveAges body target (x, z, phi)
                    |
                    v
       unmodified WaistLiftingPlaner
                    |
                    v
       q_waist_ref = [q1*, q2*, q3*]
                    |
                    v
     thread-safe OCS2 waist reference
                    |
                    v
       soft waist posture cost only
                    |
                    v
  one 21D OCS2 policy commands base+waist+arms
```

`torso_joint4` is deliberately excluded from the planar three-link IK. It
remains free for the existing OCS2 tasks and constraints unless FiveAges model
configuration explicitly assigns it another reference.

The soft cost is:

```text
0.5 * (q_waist[0:3] - q_waist_ref)^T Qwaist
      (q_waist[0:3] - q_waist_ref)
```

It is activated only after a valid explicit waist/body target has been received.
Before that event its value, gradient and Hessian are zero, preserving the
currently validated 21D behavior at startup.

## Reference ownership and safety

- `WaistLiftingPlaner` never writes a joint command.
- MoveJ and OCS2 never command the waist concurrently.
- The reference update uses a lock-free coherent snapshot shared by all OCS2 cost clones.
- NaN/Inf and malformed commands leave the previous valid reference unchanged.
- Unreachable targets use FiveAges' original line-search clipping; failure to find
  any limit-satisfying IK leaves the previous valid reference unchanged.
- HOLD continues to use its existing position-hold behavior. A reference received
  during HOLD is retained and becomes effective on the next OCS2 session.
- No base state or base input term is added by this feature.

## Implementation and validation status

### Completed: original planner adapter

The controller directly owns an `arms_controller_common::WaistLiftingPlaner`.
No FK/IK equations were copied. The adapter invokes `calculateThreeJointEndpointXzPhi`,
`initTargetLiftingLength`, `calNextPoint`, and `getPlannedTargetPose`.

The planner is called only in the non-real-time ROS callback, never inside an
OCS2 cost evaluation. A zero-duration plan obtains the planner's final clipped
endpoint without introducing a second trajectory controller.

### Completed: explicit reference channel

The adapter subscribes to `/ocs2_arm_controller/waist_reference` as a
`std_msgs/msg/Float64MultiArray` containing absolute `[x,z,phi]`. This is an
experiment-local compatibility boundary; it does not alter the existing hand
target manager or its two Isaac spheres.

### Completed: soft cost

Add `WaistReferenceCost` to `ocs2_mobile_manipulator`, with task-file keys:

```text
waistReference
{
  activate true
  weights
  {
    (0,0) 1.0
    (1,0) 1.0
    (2,0) 1.0
  }
}
```

The term remains mathematically inactive until the first valid command. Base
states and `torso_joint4` receive no contribution from this cost.

### Remaining: live Isaac validation

1. With no body target, verify unchanged stable startup behavior relative to the
   current 21D baseline.
2. Hold both hand targets fixed and move only the body target; verify joint
   1/2/3 coordination and unchanged base preference.
3. Move hand and body targets together; verify one OCS2 policy controls all 21
   states without MoveJ command contention.
4. Verify HOLD/OCS2/HOLD transitions and restart behavior.

## Deliberately excluded

- hand-target-to-waist heuristics;
- base desired pose or base comfort cost;
- distance-based base/waist/arm priority switching;
- automatic base approach;
- changes to input cost or velocity limits;
- direct joint-command output from `WaistLiftingPlaner`.
