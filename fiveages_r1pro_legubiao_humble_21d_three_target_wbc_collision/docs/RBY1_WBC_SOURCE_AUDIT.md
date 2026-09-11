# rby1-wbc source audit

## Source pin

- Upstream: `https://github.com/real-stanford/rby1-wbc.git`
- Local checkout: `external/rby1-wbc`
- Audited commit: `78fa43d480e05bbed5051d68db20bbd49d850ba7`
- License: MIT

The checkout is retained as an external reference. No code from it is linked into
the current OCS2 controller yet.

## What the implementation contains

`rby1/whole_body_ik.py` implements a MuJoCo/Mink velocity-level whole-body IK.
The decision variables include the planar free base, six torso joints, both
seven-joint arms, and the head. The two hand frame tasks are solved together
with base-ground, torso-over-base, posture, limit, and collision tasks.

The active torso coordination is not a third commanded body pose. With
`use_ik_adjustment: true`, it uses robot-specific equality relations, including
zero velocities for selected torso joints and a pitch-chain relation equivalent
to `q_torso_3 + q_torso_1 + q_torso_2 = 0`, together with a bent nominal torso
posture and torso-over-base bounds.

`control/rby1_wbc.py` converts the optimized floating-base state/velocity into a
body-frame planar command `[vx, vy, wz]`. This is relevant to the future R1 Pro
hardware adapter, although the current 21D OCS2 stack already exposes a planar
base command.

## What it does not contain

The public `solve()` API accepts left-hand, right-hand, and head targets. It does
not accept a commanded torso/body pose and therefore does not directly provide
the missing FiveAges `BODY_TRACKING` third task.

It is also not an OCS2 or Pinocchio implementation: its solver stack is MuJoCo,
Mink, and qpsolvers. Importing it directly would replace controller semantics
rather than complete the current FiveAges-derived OCS2 design.

## Reusable design evidence

The following ideas are suitable references for the R1 Pro implementation:

1. Explicit torso-chain coordination, derived again from the R1 Pro kinematics
   rather than copying RBY1 joint signs or indices.
2. A nominal bent torso posture instead of relying only on input weights.
3. Torso/center-of-mass bounds relative to the mobile base.
4. Conversion of optimized world-frame base motion to a body-frame velocity
   command.

## Remaining BODY_TRACKING work in the current OCS2 stack

To reproduce the actual three-target behavior, the current controller still
needs:

1. A full SE(3) reference for `torso_link4`, initialized from its measured pose.
2. A Pinocchio/OCS2 body frame tracking cost alongside the existing left and
   right end-effector costs.
3. Runtime mode selection: `BODY_VERTICAL` enables `bodyRelative`, while
   `BODY_TRACKING` enables the commanded body-pose task and disables the
   conflicting vertical target.
4. Thread-safe reference updates and interpolation to avoid mode-switch jumps.
5. R1 Pro-specific validation of torso coordination and limits.

The external repository therefore supplies useful public design references, but
does not by itself close the missing third-task implementation.

## Upstream checkout caveat

The audited commit records `rby1-sdk` as a gitlink but does not provide a
matching entry in `.gitmodules`. It also declares the `force_control` submodule.
This upstream metadata issue does not affect inspection of
`rby1/whole_body_ik.py`, but a fully recursive build of the repository requires
repairing or separately supplying those dependencies.
