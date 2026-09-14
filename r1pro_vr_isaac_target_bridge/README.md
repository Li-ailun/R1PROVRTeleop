# R1 Pro VR → Isaac 三目标球桥

这是独立接入模块，复用封档基线的 USD 与控制器。基线启动脚本只增加了一个默认关闭的外部桥开关；单独运行基线时行为不变。模块增加：

- Quest 左手柄相对运动 → `LeftTarget`
- Quest 右手柄相对运动 → `RightTarget`
- Quest 头显相对运动 → `BodyTarget`
- VR 与鼠标产生的三个目标球更新统一通过 streaming bridge 进入同一个 21D OCS2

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

先确认实机 `vr_data_receiver` 正在发布 `/vr_pose`。`control_mode=0` 时控制目标；进入其他 mode 时冻结三个球体且不累计 VR 运动；重新进入 mode 0 的第一帧会在当前手柄、头显和球体位姿处重新锚定，因此暂停期间的运动不会造成恢复跳变。

如果实机 `/vr_pose` 不在默认 ROS domain 0，修改 `config/bridge.env` 的 `R1PRO_VR_ROS_DOMAIN_ID`。

默认采用 `VrPose` 四元数顺序 `x,y,z,w`。平移映射已按本次实测修正为 `robot=[vr_z,-vr_x,vr_y]`；姿态使用 Galaxea 相对旋转的逆增量，再变换到 Isaac 坐标系。比例可在 `config/bridge.env` 中修改。

目标球在 Isaac 中持续跟随 VR；三目标默认以 20 Hz 发送给控制器的即时 `Pose` 入口。该入口不会为每一帧重新建立 2 秒 MoveL，因此适用于 mode 0 连续遥操作。频率可通过 `R1PRO_VR_OCS2_TARGET_RATE_HZ` 调整。

VR 启动流程会设置 `R1PRO_DISABLE_TARGET_BRIDGE=true`，因此封档基线的
`Path/MoveL` 普通旧桥不会同时启动。Isaac 中用鼠标拖动 `LeftTarget`、
`RightTarget` 或 `BodyTarget` 仍由 streaming bridge 检测并实时发送，不受影响。
正常日志只应出现：

```text
Opened synchronized three-target streaming gate
```

不应再出现：

```text
Opened synchronized three-target gate
```
