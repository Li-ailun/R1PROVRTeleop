# Simulation mode-0 analysis recording

Normal OCS2 startup remains unchanged and does not create an analysis CSV:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/start_ocs2.sh
```

Start the same simulation OCS2 path with mode-0 recording enabled:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/start_ocs2_mode0_recording.sh
```

The output path is printed on startup. The default is:

```text
logs/mode0_analysis/sim_YYYYmmdd_HHMMSS/
├── events.csv
├── event_001.csv
└── event_002.csv
```

An alternate directory can be selected for one run:

```bash
R1PRO_MODE0_ANALYSIS_DIR=/absolute/output/directory \
./scripts/start_ocs2_mode0_recording.sh
```

A numbered event starts only in control_mode 0 when x_vel is nonzero. It ends after x_vel remains zero for 0.5 seconds. Each run creates one sim session directory and one CSV per event. The recorder is read-only and does not publish control
commands or modify OCS2, Isaac, target mapping, or safety behavior.
