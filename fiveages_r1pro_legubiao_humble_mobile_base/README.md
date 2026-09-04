# R1 Pro 双臂 + 腰部 + 底盘 OCS2 实验

本目录是移动底盘联合优化的独立实验区。它从已经验证成功的
`fiveages_r1pro_legubiao_humble` 18D fixed-base 闭环继续，但不在旧目录中开发
移动底盘功能。

## 隔离边界

- 旧实验目录视为只读、可随时回归的 18D 基线。
- R1 Pro Isaac USD 不复制，固定引用旧实验中的入口：
  `/home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble/vendor/robot_usds/humanoid/Galaxea_R1/env_r1pro/empty.usd`。
- 新增配置、补丁、ROS overlay、测试结果和进度只写入本目录。
- `cache/`、`logs/`、`ros_ws/build/`、`ros_ws/install/`、`ros_ws/log/` 均为生成物。

## 目标模型

R1 Pro 使用三个独立转向轮。FiveAges 的控制节点接收底盘坐标系中的
`vx`、`vy`、`omega`，再转换为三个转向位置和三个轮毂速度。因此联合优化的首选
抽象模型不是直接把六个轮组关节加入 OCS2 状态，而是：

```text
OCS2 state (21)
  [base_x, base_y, base_yaw, torso_4, left_arm_7, right_arm_7]

OCS2 input (21)
  [base_vx, base_vy, base_omega, torso_velocity_4,
   left_arm_velocity_7, right_arm_velocity_7]

physical base adapter
  [base_vx, base_vy, base_omega]
      -> steer_joint1..3 position
      -> wheel_joint1..3 velocity
```

该布局对应 legubiao OCS2 中已有的 `OmniWheelBasedMobileManipulator`（类型 4）。
物理轮组仍存在于 USD/URDF 和 Isaac articulation 中，但从 Pinocchio 优化模型移除，
由底盘运动学适配器驱动。

## 当前状态

M2/M3 底盘运动与里程计已由 Isaac 人工验收。M4 的 21D type-4 OCS2 overlay 已完成
构建，并通过隔离 mock hardware 的初始化、controller active、FSM HOLD 和零 Twist 测试。
尚未宣称完成 Isaac 中的 21D 动态闭环；当前技术状态见 [最新进度.md](./最新进度.md)。

先验证共享资产：

```bash
./scripts/check_shared_assets.sh
```

加载开发环境：

```bash
source ./scripts/source_env.sh
```

复现旧 18D Isaac 基线（日志和锁文件写入本目录，USD/稳定运行脚本从旧目录读取）：

```bash
./scripts/start_isaac_shared_usd.sh
```

另开终端，从新目录启动旧 18D 控制基线（ROS underlay、稳定配置和桥接实现从旧目录
读取，运行时配置、CppAD 缓存和日志写入本目录）：

```bash
./scripts/start_18d_baseline_ocs2.sh
```

以后 `ros_ws/src` 中出现移动底盘 fork 包后，只构建新 overlay：

```bash
./scripts/build_overlay.sh
```

构建内容包括实验本地的 `ocs2_mobile_manipulator` 和 `ocs2_arm_controller` 两个 overlay。

## M3 底盘位姿反馈

启动带位姿反馈的底盘运行时：

```bash
./scripts/start_isaac_mobile_base.sh
```

该入口仍然只读取旧目录的共享 USD，但运行实现和 ROS bridge 位于本目录。它发布
`/r1pro/base_pose` 和 `/r1pro/odom`，不启动 OCS2。验证方法见
[docs/M3_ODOMETRY_VALIDATION.md](docs/M3_ODOMETRY_VALIDATION.md)。

## M4 21D HOLD 验证

在 Isaac 运行后，第二个终端启动 21D 控制器（默认且必须先停在 HOLD）：

```bash
./scripts/start_ocs2_mobile.sh
```

第三个终端执行只读/零运动验证：

```bash
./scripts/verify_m4_hold.sh
```

具体安全边界见 [docs/M4_21D_CONTROLLER_HOLD.md](docs/M4_21D_CONTROLLER_HOLD.md)。

## M6 双球 21D 整机测试

新版移动 Isaac 运行时会在匿名 session layer 中创建两个可拖动球体，不修改共享
USD。完成 HOLD 验证后，先启动参与度监视器，再使用安全入口切换到 OCS2：

```bash
./scripts/monitor_21d_sphere_test.sh
./scripts/enter_ocs2_sphere_mode.sh
```

紧急回 HOLD：

```bash
./scripts/emergency_hold.sh
```

完整的四终端启动顺序和球体移动阶段见
[docs/M6_DUAL_SPHERE_21D_TEST.md](docs/M6_DUAL_SPHERE_21D_TEST.md)。
