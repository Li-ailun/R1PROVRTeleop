# R1 Pro OCS2 Whole-Body Control Simulation

本项目面向 **Galaxea R1 Pro**，基于 **ROS 2 Humble + Isaac Sim + OCS2 MPC** 搭建从固定底盘双臂控制到移动底盘全身控制、再到 21D 三目标 Whole-Body Control（WBC）的仿真验证框架。

当前公开版本聚焦 **Isaac Sim 仿真与 OCS2 全身优化**，主要包含三个逐步演进的仿真模块：

```text
fiveages_r1pro_legubiao_humble/
    └── 18D fixed-base baseline

fiveages_r1pro_legubiao_humble_mobile_base/
    └── 21D mobile-base whole-body control

fiveages_r1pro_legubiao_humble_21d_three_target_wbc/
    └── 21D three-target whole-body control
```

当前推荐使用的主工程为：

```text
fiveages_r1pro_legubiao_humble_21d_three_target_wbc/
```

---

# 1. 三个仿真模块

## 1.1 18D Fixed-Base Baseline

目录：

```text
fiveages_r1pro_legubiao_humble/
```

用于固定底盘条件下验证 R1 Pro 上半身 OCS2 控制，包括：

```text
Torso       4D
Left Arm    7D
Right Arm   7D
----------------
Total      18D
```

该模块主要作为后续移动底盘版本的基础基线和 ROS 2 underlay。

---

## 1.2 21D Mobile-Base WBC

目录：

```text
fiveages_r1pro_legubiao_humble_mobile_base/
```

在 18D 上半身模型基础上加入：

```text
Mobile Base
  x
  y
  yaw
```

形成：

```text
Base        3D
Torso       4D
Left Arm    7D
Right Arm   7D
----------------
Total      21D
```

移动底盘采用全向运动学：

```text
xdot   = cos(yaw) * vx - sin(yaw) * vy
ydot   = sin(yaw) * vx + cos(yaw) * vy
yawdot = omega
```

因此 Base、Torso 和双臂均由同一个 OCS2 优化问题统一求解。

---

## 1.3 21D Three-Target WBC

目录：

```text
fiveages_r1pro_legubiao_humble_21d_three_target_wbc/
```

这是当前推荐使用的三目标仿真版本。

在 21D 全身模型基础上，同时跟踪：

```text
LeftTarget
RightTarget
BodyTarget
```

三个 6D 笛卡尔目标，并继续由同一个 OCS2 优化器统一求解：

```text
LeftTarget  ─┐
RightTarget ─┼──> 21D OCS2 ───> Base + Torso + Dual Arms
BodyTarget  ─┘
```

其中：

| Isaac Target | 作用 |
|---|---|
| `LeftTarget` | 左手 / 左末端 6D 目标 |
| `RightTarget` | 右手 / 右末端 6D 目标 |
| `BodyTarget` | `torso_link4` 的 6D 目标 |

---

# 2. 当前 21D 状态与控制结构

状态维度：

```text
Base
  x_base
  y_base
  yaw_base

Torso
  torso_joint1
  torso_joint2
  torso_joint3
  torso_joint4

Left Arm
  7 joints

Right Arm
  7 joints
```

即：

```text
3D mobile base
+ 4D torso
+ 7D left arm
+ 7D right arm
= 21D
```

对应控制量：

```text
[vx, vy, omega]
+
4 torso joint velocities
+
7 left arm joint velocities
+
7 right arm joint velocities
```

核心原则：

> **Base + Torso + Dual Arms 始终由同一个 21D OCS2 优化问题统一求解。**

---

# 3. 腰部协调参考

工程中保留 FiveAges 的 `WaistLiftingPlaner` 与 `WaistReferenceCost`。

腰部协调参考链路为：

```text
(x, z, phi)
    ↓
FiveAges WaistLiftingPlaner
    ↓
q1_ref, q2_ref, q3_ref
    ↓
WaistReferenceCost
    ↓
21D OCS2
```

其中：

```text
x    腰部上端前后方向目标位置
z    腰部上端目标高度
phi  腰部上端 / 上半身平面俯仰目标
```

`WaistLiftingPlaner` 只负责生成腰部关节参考，不直接向机器人发送关节命令；最终动作仍由 21D OCS2 统一决定。

三目标手动拖球测试中，`BodyTarget` 直接用于验证 `torso_link4` 的 6D 跟踪，因此不需要把手动 waist reference 作为三目标测试的必需启动步骤。

---

# 4. 当前验证环境

当前验证环境：

```text
Ubuntu 22.04
ROS 2 Humble
Isaac Sim 5.1
OCS2
Galaxea R1 Pro
```

Python 环境采用隔离方式：

```text
ROS 2:
  System Python 3.10

Isaac Sim:
  Python 3.11
```

ROS 2 实验通常使用：

```bash
ROS_LOCALHOST_ONLY=1
ROS_DOMAIN_ID=87
RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

环境信息可参考：

```text
ENVIRONMENT.md
VALIDATED_ENVIRONMENT.txt
collect_r1pro_environment.sh
```

---

# 5. 21D 三目标仿真运行方法

当前三目标仿真使用 **两个必需终端 + 一个可选监控终端**。

## 5.1 终端 1：启动 Isaac Sim

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc

./scripts/start_isaac_mobile_base.sh
```

等待以下内容全部加载完成：

```text
Galaxea R1 Pro
Ground / Scene
LeftTarget
RightTarget
BodyTarget
```

等待机器人、地面和三个目标均加载完成后，再启动 OCS2。

---

## 5.2 终端 2：启动 21D 三目标 OCS2

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc

./scripts/start_ocs2_mobile.sh
```

看到以下输出后即可开始操作：

```text
[PASS] BODY_TRACKING is active; drag LeftTarget, RightTarget, or BodyTarget now
```

只有看到这条 PASS 后，再开始拖动 Isaac 中的目标。

---

## 5.3 终端 3：可选监控

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc

./scripts/monitor_21d_sphere_test.sh
```

该终端用于辅助观察三目标测试中的状态、目标和控制行为。

如果只进行最基础的手动拖球验证，终端 3 不是必需项。

---

# 6. Isaac Sim 操作方法

三个目标：

```text
LeftTarget   左手目标
RightTarget  右手目标
BodyTarget   torso_link4 目标
```

Isaac Transform 快捷键：

```text
W   平移
E   旋转
F   聚焦选中对象
```

推荐操作流程：

1. 在 Stage 或 Viewport 中选中 `LeftTarget`、`RightTarget` 或 `BodyTarget`；
2. 按 `F` 聚焦目标；
3. 按 `W` 切换到平移工具；
4. 小幅拖动目标，观察机器人连续跟踪；
5. 按 `E` 切换到旋转工具；
6. 小幅旋转目标，观察末端或 torso 姿态跟踪；
7. 先做单目标验证，再进行双目标和三目标组合测试。

第一轮测试建议保持较小幅度，优先检查：

```text
位置方向正确
姿态方向正确
关节运动连续
无明显跳变
Base / Torso / Arms 协同合理
```

---

# 7. 推荐测试顺序

## 7.1 单目标位置测试

```text
LeftTarget   前 / 后 / 左 / 右 / 上 / 下
RightTarget  前 / 后 / 左 / 右 / 上 / 下
BodyTarget   小范围平移
```

## 7.2 单目标姿态测试

```text
LeftTarget   小范围 roll / pitch / yaw
RightTarget  小范围 roll / pitch / yaw
BodyTarget   小范围姿态变化
```

## 7.3 双臂组合测试

```text
双手同时前伸
双手向两侧展开
左右手不对称移动
单手保持、另一只手移动
```

## 7.4 Whole-Body 测试

```text
LeftTarget + RightTarget + BodyTarget
```

重点观察：

```text
末端误差
BodyTarget 误差
底盘是否出现无意义摆动
腰部是否出现不必要补偿
左右臂是否连续
joint limit 是否被频繁逼近
```

---

# 8. 当前 Self-Collision 状态

**当前自碰撞约束仍未启用。**

这一版首先用于：

- 检查 R1 Pro 当前几何模型；
- 设计 collision volume；
- 确认需要参与 self-collision 的 link / body；
- 验证三目标 WBC 在无 self-collision 约束时的基本运动范围；
- 为后续碰撞约束提供可重复的测试动作。

因此当前阶段：

> **OCS2 能求出一个解，并不代表该解已经满足自碰撞安全。**

在 self-collision 正式启用之前，应使用小范围目标变化，并人工观察：

```text
left arm  ↔ torso
right arm ↔ torso
left arm  ↔ right arm
left wrist / gripper  ↔ torso
right wrist / gripper ↔ torso
```

---

# 9. 当前控制链路

```text
                 LeftTarget 6D
                       │
                 RightTarget 6D
                       │
                  BodyTarget 6D
                       │
                       ▼
              ┌──────────────────┐
              │     21D OCS2     │
              └──────────────────┘
                       │
           ┌───────────┼───────────┐
           │           │           │
           ▼           ▼           ▼
         Base         Torso       Arms
          3D           4D          14D
```

OCS2 是当前仿真系统唯一的全身优化器。

---

# 10. 关键源码与脚本

当前主工程：

```text
fiveages_r1pro_legubiao_humble_21d_three_target_wbc/
```

常用脚本：

```text
scripts/start_isaac_mobile_base.sh
scripts/start_ocs2_mobile.sh
scripts/monitor_21d_sphere_test.sh
```

OCS2 主体：

```text
ros_ws/src/ocs2_mobile_manipulator/
```

控制器：

```text
ros_ws/src/ocs2_arm_controller/
```

配置：

```text
config/omni_mobile_humble.info
config/robot.mobile.yaml
```

---

# 11. 三个模块的关系

```text
18D Fixed-Base Baseline
fiveages_r1pro_legubiao_humble
        │
        ▼
21D Mobile-Base WBC
fiveages_r1pro_legubiao_humble_mobile_base
        │
        ▼
21D Three-Target WBC
fiveages_r1pro_legubiao_humble_21d_three_target_wbc
```

三个模块分别用于：

```text
固定底盘上半身验证
        ↓
加入移动底盘的21D全身控制
        ↓
加入 Left / Right / Body 三个6D目标
```

推荐新实验优先从第三个模块开始。

---

# 12. 快速复现流程

```text
1. Clone repository

2. 阅读 ENVIRONMENT.md

3. 配置：
   Ubuntu 22.04
   ROS 2 Humble
   Isaac Sim 5.1

4. 完成对应 ROS 2 workspace 构建

5. Terminal 1
   ./scripts/start_isaac_mobile_base.sh

6. 等待机器人、地面和三个目标全部加载

7. Terminal 2
   ./scripts/start_ocs2_mobile.sh

8. 等待：
   [PASS] BODY_TRACKING is active; drag LeftTarget, RightTarget, or BodyTarget now

9. 可选 Terminal 3
   ./scripts/monitor_21d_sphere_test.sh

10. Isaac 中：
    W = 平移
    E = 旋转
    F = 聚焦

11. 先做小范围单目标测试，再进行双臂和三目标组合测试
```

完整启动命令：

### Terminal 1

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc

./scripts/start_isaac_mobile_base.sh
```

### Terminal 2

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc

./scripts/start_ocs2_mobile.sh
```

### Terminal 3（可选）

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc

./scripts/monitor_21d_sphere_test.sh
```

---

# 13. 当前公开仿真范围

当前公开版本的核心内容为：

```text
Galaxea R1 Pro
+
Isaac Sim
+
OCS2
+
18D Fixed-Base Baseline
+
21D Mobile-Base WBC
+
21D Three-Target WBC
+
Mobile Base 3D
+
Torso 4D
+
Dual Arms 14D
+
LeftTarget 6D
+
RightTarget 6D
+
BodyTarget 6D
```

当前三目标版本首先用于：

```text
Whole-body motion optimization
Three-target tracking
Base / Torso / Dual-Arms coordination
Collision-volume inspection
Self-collision constraint design
```

其中 self-collision 尚未启用。
