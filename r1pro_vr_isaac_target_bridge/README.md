# R1 Pro VR → Isaac 三目标球桥

这是独立接入模块，不修改现有 FiveAges/21D WBC 目录。它复用封档基线的 USD 与控制器，并增加：

- Quest 左手柄相对运动 → `LeftTarget`
- Quest 右手柄相对运动 → `RightTarget`
- Quest 头显相对运动 → `BodyTarget`
- 三个目标球仍通过原同步桥进入同一个 21D OCS2

坐标采用启动锚定：收到三个位姿反馈和第一帧有效 `/vr_pose` 时，把当前 VR 姿态与当前三个 Isaac 目标对齐。因此不会把 Quest tracking-space 的绝对位置直接当作机器人世界坐标。

实机 VR DDS 与仿真 DDS 被隔离：入口进程只读取实机 `/vr_pose`，通过 localhost UDP 传递 VR 帧；Isaac/OCS2 仍保持 `ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1`。

## 启动

终端 1：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/start_isaac_vr_targets.sh
```

终端 2：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/start_ocs2.sh
```

终端 3（可选）：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/monitor.sh
```

先确认实机 `vr_data_receiver` 正在发布 `/vr_pose`。`engage_by_operator` 的上升沿会按当前位置重新锚定；`disengage_by_operator` 会冻结目标。

如果实机 `/vr_pose` 不在默认 ROS domain 0，修改 `config/bridge.env` 的 `R1PRO_VR_ROS_DOMAIN_ID`。

默认假定 `VrPose` 四元数顺序为 `x,y,z,w`，坐标变换为 `robot=[-vr_z,-vr_x,vr_y]`。比例可在 `config/bridge.env` 中修改。
