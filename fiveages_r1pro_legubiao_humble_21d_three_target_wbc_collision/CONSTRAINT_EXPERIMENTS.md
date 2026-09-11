# R1 Pro 21D constraint experiments

This directory is the only workspace for subsequent constraint experiments.
The validated baseline remains frozen at:

`/home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base`

## Copied baseline

- Copy date: 2026-09-07
- Validated manual waist target: `[x, z, phi] = [0.10, 0.65, 0.00]`
- Operation: start Isaac, start 21D OCS2, then manually send the waist reference.
- The copy includes the baseline build/install products so its initial runtime
  behavior is identical to the validated directory.

Baseline file hashes at the time of copying:

```text
e97d736061b7dfbd0aa2f3172a27098771ec3c5084512c1593d10123d1439d4a  config/omni_mobile_humble.info
938319b658587faae1bbe4640b2dcc99fcc1e235a0122d0a1fdd70cb46f71013  config/robot.mobile.yaml
6d98037957b3db4dbb8c1f1076ff6e4273ca2be18a603c112eb3cf4baa4bfdea  scripts/start_isaac_mobile_base.sh
595facf66b5595c9b4145489cb35e1251ac5ae59db1afff300c4d0539dc43d4a  scripts/start_ocs2_mobile.sh
4639725ab733b7a6584bcdb9fc64f5348fad491a9c0f3e5b530efd88f4f38ae8  scripts/send_waist_reference.sh
```

## Rules

1. Do not modify the validated baseline directory.
2. Make all new costs, constraints, parameters, scripts, and rebuilds here.
3. Add one independently switchable constraint at a time.
4. Keep each constraint disabled by default until its isolated test passes.
5. Record the objective, equations, parameters, test command, result, and
   rollback point for every experiment.
6. Preserve the existing FiveAges planner and 21D state ordering unless an
   experiment explicitly studies one of those components.

## Planned experiment order

1. Waist posture/reference allocation diagnostics.
2. Three-joint waist coordination cost.
3. Torso-link pitch/pose cost, if joint-space coordination is insufficient.
4. Joint velocity and acceleration shaping.
5. Joint-limit margin cost.
6. Self-collision and environment-collision constraints.
7. Base workspace/comfort cost only if later behavior requires it.

Each stage must retain a switch that restores the copied baseline behavior.
