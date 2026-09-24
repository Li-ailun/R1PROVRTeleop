# Mode-0 analysis recording

Normal OCS2 startup is unchanged and does not create an analysis CSV:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge
./scripts/start_ocs2.sh
```

To start the same OCS2 path with mode-0 analysis recording enabled:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge
./scripts/start_ocs2_mode0_recording.sh
```

The terminal prints the exact output file. By default it is written under:

```text
logs/mode0_analysis/real_YYYYmmdd_HHMMSS/
├── events.csv
├── event_001.csv
└── event_002.csv
```

An alternate output directory can be selected for one run:

```bash
R1PRO_MODE0_ANALYSIS_DIR=/absolute/output/directory \
./scripts/start_ocs2_mode0_recording.sh
```

A numbered event starts only in control_mode 0 when x_vel is nonzero. It ends after x_vel remains zero for 0.5 seconds. Each run creates one real session directory and one CSV per event.
The recorder is read-only: it does not publish commands or modify OCS2.

Each row captures the latest VR head/controller poses, three target poses,
three current poses, odometry, raw `/cmd_vel`, the final real chassis command,
18D OCS2 joint command, 18D measured joint state, body-gate/base-motion state,
FSM state, and per-topic data age.
