# FiveAges R1 Pro + legubiao OCS2 (ROS 2 Humble)

本目录是可独立构建的 R1 Pro 仿真实验，目标是在 Ubuntu 22.04 / ROS 2 Humble 上组合：

- FiveAges 的 Galaxea R1 Pro URDF/Xacro、公开控制框架和 ROS 2 接口；
- legubiao 的公开 OCS2/Pinocchio 算法；
- 后续单独加入 Galaxea `VrPose` 到 FiveAges 原生 XR 输入的协议适配器。

本实验不修改目录外的旧项目，也不宣称复现 FiveAges 未公开的
`ocs2_wbc_controller` / `ocs2_humanoid` 二进制实现。公开算法替代层必须明确标注。

## 目录

```text
vendor/                 已收敛到 R1 Pro 运行闭包的上游源码与模型
ros_ws/src/             指向 vendor 的 colcon 符号链接
config/                 18D fixed-base OCS2 配置
scripts/                统一入口脚本
docs/                   审计与设计文档
```

`ros_ws/build`、`ros_ws/install`、`ros_ws/log`、`cache` 和 `logs` 都是本地生成物，
不进入仓库。运行脚本会按需创建缓存和日志目录。

## 当前结论

- 精简后的源码已从空构建完成 27 个 ROS/OCS2 包，包括
  `ocs2_mobile_manipulator`、Pinocchio、自碰撞库和 `ocs2_arm_controller`。
- FiveAges R1/R1 Pro description 是纯资源包，可沿用原版。
- FiveAges 当前公开控制代码面向 Jazzy 的新版 `ros2_control` API；Humble 需要机械兼容层。
- FiveAges 完整 WBC 核心未出现在公开源码中，因此本实验会以 legubiao 的
  `ocs2_mobile_manipulator` 实现双末端 + torso 的 fixed-base 联合优化；不得把它写成
  FiveAges 私有算法的逐行复刻。

## 构建

在仓库中的 `fiveages_r1pro_legubiao_humble` 目录执行：

```bash
./scripts/build_stack.sh
./scripts/generate_fixed_base_urdf.sh
```

首次构建 SQP 依赖时会由上游 CMake 下载 BLASFEO/HPIPM；因此需要联网。生成的
fixed-base URDF 在 OCS2 规则下固定夹爪和轮组，Pinocchio reduced model 为
`nq=18, nv=18`。

## Isaac fixed-base 实验

最终仿真器是 Isaac Sim 5.1。实验直接打开 FiveAges 场景
`vendor/robot_usds/humanoid/Galaxea_R1/env_r1pro/empty.usd`；该场景已经包含
R1 Pro articulation 和 FiveAges ROS 2 OmniGraph。仓库只保留从该入口递归解析
得到的 25 个本地 USD 层，清单见 `docs/USD_RUNTIME_CLOSURE.txt`。

终端 1：

```bash
./scripts/start_isaac_r1pro.sh
```

Isaac 开始播放后，在终端 2：

```bash
./scripts/start_ocs2_isaac.sh
```

仿真边界沿用 FiveAges 原始话题：Isaac 发布 `/isaac/joint_states`，控制器发布
`/isaac/joint_command`。当前公开源码能够实现的 fixed-base 范围是
4 轴腰部 + 左臂 7 轴 + 右臂 7 轴联合解算；不冒充未公开的移动 WBC 插件。

R1 Pro USD 的 `right_joint2` 关节坐标轴与机器人 URDF 符号相反。Isaac 模式下
`topic_based_ros2_control` 会在仿真边界对该轴的状态和命令双向取反；OCS2、
Pinocchio 和实机侧仍保持原 URDF 关节语义。

两个入口默认设置 `ROS_LOCALHOST_ONLY=1`、`ROS_DOMAIN_ID=87`，避免测试命令
进入同一局域网内的真实机器人 ROS 图。所有测试终端也必须使用相同环境变量。

## Isaac 双末端目标球

Isaac 启动后会在 Stage 中创建：

```text
/World/OCS2Targets/LeftTarget   青色，左末端目标
/World/OCS2Targets/RightTarget  红色，右末端目标
```

每个球带有局部 RGB 姿态轴：红色 X、绿色 Y、蓝色 Z。目标刚创建时颜色较暗；
启动 OCS2 栈并收到对应的 `left_current_pose` / `right_current_pose` 后，目标会单次
对齐到机器人实测末端位姿并变亮。只有变亮后的目标才会发送命令，避免硬编码初值
导致机器人跳动。

控制器进入 OCS2 状态后，在 Isaac Stage 树中选择 `LeftTarget` 或 `RightTarget`：

```text
W  平移目标
E  旋转目标
F  将视图聚焦到已选目标
```

建议第一次只沿单轴移动约 1 cm。目标以最高 20 Hz 经 localhost UDP 发送到独立
Humble 桥，再发布到 `/left_target/stamped` 或 `/right_target/stamped`。Isaac
每帧处理的 UDP 数量有上限，ROS 回传位姿也经过限频，避免网络回调占满 Kit UI
线程。
# Fixed-base 18D dual-sphere run

The fixed-base experiment now uses the same two-command workflow and 6D Isaac
target gizmos as the 21D mobile experiment. The targets are session-only edits:
select `LeftTarget` or `RightTarget`, use `W` to translate, `E` to rotate and
`F` to focus.

Terminal 1:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble
./scripts/start_isaac_fixed_base.sh
```

Terminal 2 (starts the bridge/controller, waits for active, and enters FSM 3):

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble
./scripts/start_ocs2_fixed_base.sh
```

Optional terminal 3:

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble
./scripts/monitor_18d_sphere_test.sh
```
