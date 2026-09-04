# M6 dual-sphere 21D integration test

This test evaluates the complete R1 Pro simulation chain:

```text
Isaac session-only dual spheres
  -> localhost UDP
  -> FSM-gated ROS bridge with unrestricted sphere transforms
  -> left/right_target/stamped
  -> 21D OCS2 (base 3 + torso 4 + arms 14)
  -> upper-body joint commands + protected cmd_vel
  -> FiveAges three-steering-wheel articulation
```

The source USD remains in the validated baseline directory. Target prims and
all target transforms are authored in Isaac's anonymous session layer.

## Safety gates

- Targets are rejected unless `fsm_state == 3`.
- Entering OCS2 does not enable targets immediately: a six-second zero-target
  stillness gate must first keep upper-body drift below 0.02 rad, base drift
  below 0.005 m / 0.01 rad, and idle base commands below 0.01 m/s / 0.02 rad/s.
- Nominal-posture regularization applies only to the 18 torso/arm states. The
  three base-state weights remain zero so the base can participate in
  whole-body target tracking.
- The nominal posture is recaptured from the measured HOLD pose on every OCS2
  entry; re-entering from a nonzero safe pose therefore does not command a
  return to the configuration-file home pose.
- Sphere translation and rotation are not limited by the target bridge.
- Base command limits remain 0.20 m/s planar and 0.30 rad/s yaw.
- Base command watchdog is 0.20 s; odometry watchdog is 0.25 s.
- `emergency_hold.sh` requests HOLD and publishes a zero Twist.
- The whole-body monitor requests HOLD on non-finite feedback or a command
  escaping the post-watchdog velocity limits.

## Formal progression

Use four terminals. Existing pre-M6 Isaac and OCS2 processes must first be
stopped with Ctrl+C because Python runtime changes are loaded only at process
startup.

Terminal 1:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/start_isaac_mobile_base.sh
```

Wait until both spheres appear and the odometry origin is initialized.

Terminal 2:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/start_ocs2_mobile.sh
```

Wait for `HOLD state entered` and for both spheres to change from dark to
bright.

Terminal 3:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/monitor_21d_sphere_test.sh
```

Terminal 4:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/enter_ocs2_sphere_mode.sh
```

The entry script repeats the full HOLD gate, enters OCS2 with targets disabled,
checks six seconds of zero-target stillness, and only then arms the target
bridge. If this check fails it automatically returns to HOLD; do not drag a
sphere.

Then progress through these motions:

1. Arm-only check: translate either sphere and observe its arm response.
2. Coupled check: move both spheres together in one planar direction, keeping
   their separation and orientation approximately fixed.
3. Waist/common-height check: raise or lower both spheres together.
4. Whole-body reach check: freely move and rotate both spheres while observing
   base, torso and both-arm participation in the monitor.
5. Run `emergency_hold.sh`, then stop the monitor with Ctrl+C and inspect its
   maximum-participation summary.

The stop command can be issued from any sourced/new terminal:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/emergency_hold.sh
```

The bridge deliberately imposes no translation or rotation envelope on either
sphere. The robot model, OCS2 costs and joint constraints still determine how
an unreachable target is approximated.

## 6D pose operation in Isaac

Each target is a center sphere with a local RGB orientation triad: red is +X,
green is +Y and blue is +Z. Select `LeftTarget` or `RightTarget` by clicking its
center sphere (or selecting it in the Stage tree). Use `W` for translation and
`E` for rotation. The complete position and quaternion are relayed unchanged to
the corresponding OCS2 target topic.
