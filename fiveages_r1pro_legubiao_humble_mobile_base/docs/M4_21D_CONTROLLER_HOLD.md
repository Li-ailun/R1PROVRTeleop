# M4: 21D controller overlay and HOLD gate

The experiment-local `ocs2_arm_controller` represents the optimization state as:

```text
[base_x, base_y, base_yaw,
 torso_joint1..4,
 left_joint1..7,
 right_joint1..7]
```

The matching input is body-frame `base_vx`, `base_vy`, `base_omega`, followed by
the 18 upper-body joint velocities. OCS2 uses model type 4
(`OmniWheelBasedMobileManipulator`). The physical steering and wheel joints remain
outside OCS2 and are driven by the FiveAges USD `/cmd_vel` adapter.

Safety boundaries:

- `/r1pro/odom` older than 0.25 s forces HOLD and zero Twist.
- OCS2 publishes `/r1pro/ocs2_cmd_vel`; a 0.20 s watchdog relays it to `/cmd_vel`.
- planar speed is hard-limited to 0.20 m/s and yaw rate to 0.30 rad/s.
- HOLD, HOME, MOVEJ, policy wait, FSM transitions and lifecycle exits publish zero Twist.
- the mobile CppAD cache is separate from the validated fixed-base cache.
- Isaac replaces the embedded 0.1 deadzone with 0.001 in its session layer only; the shared USD file is not written.

Validation sequence:

1. Start `scripts/start_isaac_mobile_base.sh`.
2. Start `scripts/start_ocs2_mobile.sh` in another terminal.
3. Wait for the controller to become active and remain in HOLD.
4. Run `scripts/verify_m4_hold.sh` in a third terminal.

M4 does not authorize switching to OCS2. Dynamic 21D motion is the next gated milestone.
