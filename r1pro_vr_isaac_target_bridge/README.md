# R1 Pro VR → Isaac 三目标球桥

这是独立接入模块，复用封档基线的 USD 与控制器。基线启动脚本只增加了一个默认关闭的外部桥开关；单独运行基线时行为不变。模块增加：

- Quest 左手柄相对运动 → `LeftTarget`
- Quest 右手柄相对运动 → `RightTarget`
- Quest 头显相对运动 → `BodyTarget`
- VR 与鼠标产生的三个目标球更新统一通过 streaming bridge 进入同一个 21D OCS2

坐标采用启动锚定：收到三个位姿反馈和第一帧有效 `/vr_pose` 时，把当前 VR 姿态与当前三个 Isaac 目标对齐。因此不会把 Quest tracking-space 的绝对位置直接当作机器人世界坐标。

实机 VR DDS 与仿真 DDS 被隔离：入口进程只读取实机 `/vr_pose`，通过 localhost UDP 传递 VR 帧；Isaac/OCS2 仍保持 `ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1`。

## 统一 OCS2 真源

仿真与实机统一使用 FiveAges 21D WBC 中的 OCS2 模型、算法、cost、
constraint 和正式参数。本桥只负责 VR/Isaac 目标映射和仿真传输，不保存
OCS2 源码副本，也不追加优化策略。

首次使用或修改共享 OCS2 源码后统一编译：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc
./scripts/build_overlay.sh
```

`start_ocs2.sh` 会强制验证 `ocs2_mobile_manipulator` 和
`ocs2_arm_controller` 都来自 FiveAges 统一安装目录，否则拒绝启动。动态底盘保持
直接采用已有单轴 BodyTarget 门控结论：X 释放底盘 x，Y 释放底盘 y；目标停止且
Isaac odom 稳定后捕获新的 x/y/yaw 保持点，不再次进行 X/Y 比例判断。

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

Pink-style dynamic base reference is enabled by default. To run a temporary
gate-only comparison without the OCS2 base-hold cost:

```bash
export R1PRO_DYNAMIC_BASE_REFERENCE_ENABLED=false
./scripts/start_ocs2.sh
```

This changes only the generated runtime task for that launch. The BodyTarget
single-axis gate remains enabled, and a new terminal returns to the default
base-reference setting.

终端 3（可选）：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/monitor.sh
```

先确认实机 `vr_data_receiver` 正在发布 `/vr_pose`。`control_mode=0` 时控制目标；进入其他 mode 时冻结三个球体且不累计 VR 运动；重新进入 mode 0 的第一帧会在当前手柄、头显和球体位姿处重新锚定，因此暂停期间的运动不会造成恢复跳变。

如果实机 `/vr_pose` 不在默认 ROS domain 0，修改 `config/bridge.env` 的 `R1PRO_VR_ROS_DOMAIN_ID`。

默认采用 `VrPose` 四元数顺序 `x,y,z,w`。平移映射已按本次实测修正为 `robot=[vr_z,-vr_x,vr_y]`；姿态使用 Galaxea 相对旋转的逆增量，再变换到 Isaac 坐标系。比例可在 `config/bridge.env` 中修改。

左右夹爪使用与实机相同的 VR 按键语义：仅在 `control_mode=0` 时，
`left_gripper_close` 或 `right_gripper_close` 的 `false -> true` 上升沿切换
对应夹爪状态。Isaac 夹爪闭合目标为 `0.0 m`、张开目标为 `0.05 m`，
通过 `/isaac/joint_states` 判断当前状态，并向 `/isaac/joint_command` 发送
每侧两个夹爪关节的位置命令。按住按键不会重复切换。

HMD 水平位移会经过严格单轴门控。最新实时数据
`logs/body_horizontal_gate/gate_test_20260918_121226.csv` 已确认当前
`map_vector()` 输出轴与操作者动作一致，因此不再应用固定朝向旋转：

```text
forward = mapped_x
left    = mapped_y
```

这里刻意不写死某次 VR 启动得到的 45.5° 补偿，因为 VR 世界坐标方向会
随重启/重新定位变化；固定补偿已被实测证明会把本来正确的轴重新旋歪。

门控使用 150 ms 净位移窗口，只允许 `FORWARD_BACK` 或 `LEFT_RIGHT`
其中一个方向的当前帧增量进入 `BodyTarget`；不满足比例的水平增量立即
丢弃，不累计、不延迟补发。HMD 高度、HMD 姿态和左右手映射不经过此
门控。进入 mode 0 时会清空窗口和累计位移，mode 2 期间的运动不会带入。
参数集中在 `config/bridge.env`：

```text
R1PRO_BODY_HORIZONTAL_GATE_ENABLED=true
R1PRO_BODY_GATE_WINDOW_SEC=0.30
R1PRO_BODY_GATE_ACTIVATION_M=0.005
R1PRO_BODY_GATE_ENTER_RATIO=1.8
R1PRO_BODY_GATE_LATERAL_ENTER_RATIO=0.8
R1PRO_BODY_GATE_HOLD_RATIO=0.8
R1PRO_BODY_GATE_RELEASE_M=0.002
```

门控默认开启。临时进行无门控基准对比时，在启动 Isaac 的同一个终端执行：

```bash
export R1PRO_BODY_HORIZONTAL_GATE_ENABLED=false
./scripts/start_isaac_vr_targets.sh
```

`false` 会让 BodyTarget 水平位置完全走加入门控前的绝对锚定映射，X/Y
可以同时变化。该环境变量只影响当前终端；新终端直接运行启动脚本时，
`bridge.env` 会恢复默认 `true`。启动日志中的 `horizontal_gate=True/False`
可用于确认本次状态。

不启动 Isaac、OCS2 或机器人命令，仅用实时 `/vr_pose` 验证门控准确度：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge
./scripts/test_body_horizontal_gate_live.sh
```

脚本依次提示静止、前进、后退、左移、右移并重复五轮，实时打印识别率、
错误轴比例、符号正确率和激活延迟。逐帧数据写入
`logs/body_horizontal_gate/gate_test_*.csv`。该工具直接复用正式门控类和
相同参数，不发布任何 ROS topic。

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
