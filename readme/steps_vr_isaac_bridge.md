当前映射：

```text
Quest 左手柄 → Isaac LeftTarget
Quest 右手柄 → Isaac RightTarget
Quest 头显   → Isaac BodyTarget
                     ↓
             三目标 21D OCS2
                     ↓
       底盘3D + 腰部4D + 双臂14D
```

采用相对位姿锚定：启动时的手柄、头显位置对应当前三个目标球，之后只映射相对运动，避免目标突然跳变。

启动前，实机的 `vr_data_receiver` 发布：
```bash
tmux new-session -d -s vr_receiver_only \
'bash -lc "source ~/galaxea/install/setup.bash && \
ros2 run teleoperation_ros2 vr_vr_data_receiver_node \
--ros-args \
-r __node:=vr_data_receiver \
-p robot_name:=R1PRO \
-p enable_engage_by_operator:=false"'
```

这条命令不会启动：
/vr_controller
只启动：
/vr_data_receiver
        ↓
/vr_pose


终端 1：启动 VR 接入版 Isaac

默认加入门控：
```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/start_isaac_vr_targets.sh
```

临时取消门控：
```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
R1PRO_BODY_HORIZONTAL_GATE_ENABLED=false \
./scripts/start_isaac_vr_targets.sh
```


终端中应该陆续出现：

```text
Received first /vr_pose frame
Captured left Isaac anchor
Captured right Isaac anchor
Captured body Isaac anchor
VR zero pose anchored to current three Isaac targets
```

终端 2：启动原三目标 21D OCS2

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/start_ocs2.sh
```

记录模式：
```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/start_ocs2_mode0_recording.sh
#
- CSV默认保存到：
logs/mode0_analysis/mode0_YYYYmmdd_HHMMSS.csv
```

等待：

```text
[PASS] OCS2 is active; drag either Isaac sphere now
```

这时直接移动头显和两个手柄，三个球体应同步运动，机器人跟随解算。

终端 3：可选监控

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/monitor.sh
```

实机 VR 和仿真 ROS 已隔离：

```text
实机 /vr_pose：ROS_DOMAIN_ID=0，允许局域网
仿真 OCS2：   ROS_DOMAIN_ID=87，LOCALHOST_ONLY=1
```

如果实机 `/vr_pose` 使用的不是 domain 0，修改：

[bridge.env](/home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge/config/bridge.env)

中的：

```bash
R1PRO_VR_ROS_DOMAIN_ID=0
```

完整说明在 [README.md](/home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge/README.md)。