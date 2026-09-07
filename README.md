# R1 Pro VR Teleoperation with OCS2

本项目面向 **Galaxea R1 Pro** 机器人，在 **Isaac Sim** 中实现移动底盘、腰部和双臂的统一控制，并基于 **OCS2 MPC** 进行全身运动优化。

当前仓库主要包含：

* R1 Pro 18D 固定底盘 OCS2 基线
* R1 Pro 21D 全身 OCS2 控制
* 全向移动底盘控制
* 双臂末端 6D 目标控制
* Isaac Sim 双目标球交互
* FiveAges `WaistLiftingPlaner`
* 基于 `(x, z, phi)` 的腰部协调参考
* `WaistReferenceCost` 腰部软约束
* Base + Waist + Dual Arms 统一 OCS2 优化

---

# 1. 当前 21D 控制结构

当前移动版本的 OCS2 状态 / 控制维度为 21D：

```text
Base:
  x_base
  y_base
  yaw_base

Torso:
  torso_joint1
  torso_joint2
  torso_joint3
  torso_joint4

Left Arm:
  7 joints

Right Arm:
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

对应控制量为：

```text
[vx, vy, omega]
+
4 torso joint velocities
+
7 left arm joint velocities
+
7 right arm joint velocities
```

整个机器人由同一个 OCS2 优化器统一求解。

移动底盘采用全向运动学：

```text
xdot   = cos(yaw) * vx - sin(yaw) * vy
ydot   = sin(yaw) * vx + cos(yaw) * vy
yawdot = omega
```

因此 OCS2 可以同时优化：

```text
Mobile Base
+
Torso
+
Left Arm
+
Right Arm
```

---

# 2. 腰部参考控制

当前稳定版本使用 FiveAges 原始：

```text
WaistLiftingPlaner
```

腰部输入不是直接指定三个关节角，而是给定：

```text
(x, z, phi)
```

其中：

```text
x    腰部上端在前后方向的目标位置
z    腰部上端目标高度
phi  腰部上端 / 上半身的平面俯仰目标
```

控制链路为：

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
        ↓
Base + Waist + Dual Arms
```

需要注意：

`WaistLiftingPlaner` **不会直接向机器人发送腰部关节命令**。

它只负责根据 `(x, z, phi)` 计算：

```text
q1_ref
q2_ref
q3_ref
```

这些关节参考随后通过：

```text
WaistReferenceCost
```

作为软约束加入原来的 21D OCS2 优化问题。

因此最终机器人控制权始终属于：

```text
21D OCS2
```

并不存在额外的独立腰部控制器与 OCS2 抢占控制权。

---

# 3. 当前验证环境

当前稳定版本已经在以下环境中完成验证：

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

ROS 2 实验默认使用：

```bash
ROS_LOCALHOST_ONLY=1
ROS_DOMAIN_ID=87
RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

完整的软件版本、CUDA、编译器、ROS 包、Python 环境、IsaacLab、Pinocchio 以及依赖验证结果见：

```text
ENVIRONMENT.md
VALIDATED_ENVIRONMENT.txt
```

环境采集脚本：

```text
collect_r1pro_environment.sh
```

建议首次部署时优先阅读：

```text
ENVIRONMENT.md
```

---

# 4. 仓库结构

两个主要工程目录为：

```text
fiveages_r1pro_legubiao_humble/
```

和：

```text
fiveages_r1pro_legubiao_humble_mobile_base/
```

其中：

```text
fiveages_r1pro_legubiao_humble
        ↓
18D fixed-base baseline
        ↓
ROS 2 underlay
```

```text
fiveages_r1pro_legubiao_humble_mobile_base
        ↓
21D mobile-base version
        ↓
ROS 2 overlay
```

21D mobile 版本依赖 fixed-base baseline 的 ROS workspace。

---

# 5. 构建

首先进入仓库：

```bash
cd R1PROVRTeleop
```

## 5.1 Baseline underlay

首次构建前，需要保证：

```text
fiveages_r1pro_legubiao_humble/ros_ws/install/setup.bash
```

已经存在。

也就是说 fixed-base baseline workspace 必须已经完成构建。

21D mobile overlay 会将其作为 underlay 使用。

---

## 5.2 Mobile overlay

进入移动版本：

```bash
cd fiveages_r1pro_legubiao_humble_mobile_base
```

执行：

```bash
./scripts/build_overlay.sh
```

该脚本会加载：

```text
ROS 2 Humble
        ↓
fiveages_r1pro_legubiao_humble/ros_ws/install
        ↓
fiveages_r1pro_legubiao_humble_mobile_base/ros_ws
```

并构建当前 21D mobile overlay。

构建完成后应存在：

```text
fiveages_r1pro_legubiao_humble_mobile_base/ros_ws/install/setup.bash
```

---

# 6. 运行

当前稳定版本采用 **三个终端**。

---

## Terminal 1：启动 Isaac Sim

进入移动版本目录：

```bash
cd R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
```

启动：

```bash
./scripts/start_isaac_mobile_base.sh
```

启动后会加载：

* Galaxea R1 Pro
* 移动底盘
* 双臂
* 腰部
* Isaac Sim 场景
* OCS2 左右末端目标球
* ROS 2 / Isaac 通信接口

正常情况下，Isaac Sim 应能够成功加载完整 R1 Pro USD 场景。

---

## Terminal 2：启动 21D OCS2

打开第二个终端：

```bash
cd R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
```

执行：

```bash
./scripts/start_ocs2_mobile.sh
```

当前运行的 OCS2 模型为：

```text
Base       3D
Torso      4D
Left Arm   7D
Right Arm  7D
----------------
Total     21D
```

此时原始 21D OCS2 已经可以正常控制：

```text
Base
+
Torso
+
Dual Arms
```

腰部 reference 功能已经加载，但在收到有效 waist reference 之前，不会施加用户指定的腰部参考目标。

---

## Terminal 3：发送腰部 `(x, z, phi)` 参考

打开第三个终端：

```bash
cd R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
```

当前稳定版本直接使用：

```bash
./scripts/send_waist_reference.sh 0.10 0.65 0.00
```

三个参数分别为：

```text
x   = 0.10 m
z   = 0.65 m
phi = 0.00 rad
```

当前已经稳定验证的参考为：

```text
requested = [0.100, 0.650, 0.000]
```

FiveAges `WaistLiftingPlaner` 会将其转换为协调腰部关节参考。

一个已验证结果约为：

```text
q_ref ≈ [0.405, -0.480, 0.075]
```

随后：

```text
q1_ref
q2_ref
q3_ref
```

通过 `WaistReferenceCost` 作为软约束进入原来的 21D OCS2。

控制器日志中应出现类似：

```text
Waist ref x/z/phi requested=[0.100 0.650 0.000], ... q=[... ... ...]
```

出现该日志表示 `(x, z, phi)` 已经被成功接收，并生成了有效的腰部关节参考。

---

# 7. 三步快速启动

完成环境配置和构建以后，稳定版本只需要三个终端。

## 1. Isaac Sim

```bash
cd R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/start_isaac_mobile_base.sh
```

## 2. 21D OCS2

```bash
cd R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/start_ocs2_mobile.sh
```

## 3. Waist Reference

```bash
cd R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/send_waist_reference.sh 0.10 0.65 0.00
```

即：

```text
Terminal 1
    ↓
Isaac Sim + R1 Pro

Terminal 2
    ↓
21D OCS2

Terminal 3
    ↓
Waist Reference
(0.10, 0.65, 0.00)
```

---

# 8. 当前控制链路

```text
             Left EE Target Sphere
                      │
                      │
             Right EE Target Sphere
                      │
                      │
                      ▼
              End-Effector Cost
                      │
                      │
        ┌─────────────┴─────────────┐
        │                           │
        │                           │
(x, z, phi) Waist Reference         │
        │                           │
        ▼                           │
WaistLiftingPlaner                  │
        │                           │
        ▼                           │
q1_ref q2_ref q3_ref                │
        │                           │
        ▼                           │
WaistReferenceCost                  │
        │                           │
        └─────────────┬─────────────┘
                      │
                      ▼
              ┌───────────────┐
              │   21D OCS2    │
              └───────────────┘
                      │
          ┌───────────┼───────────┐
          │           │           │
          ▼           ▼           ▼
        Base        Torso        Arms
         3D           4D          14D
```

OCS2 始终是唯一的全身优化与控制器。

---

# 9. 关键源码

## 9.1 21D mobile OCS2

```text
fiveages_r1pro_legubiao_humble_mobile_base/
```

---

## 9.2 WaistReferenceCost

头文件：

```text
fiveages_r1pro_legubiao_humble_mobile_base/
ros_ws/src/ocs2_mobile_manipulator/
include/ocs2_mobile_manipulator/cost/WaistReferenceCost.h
```

实现：

```text
fiveages_r1pro_legubiao_humble_mobile_base/
ros_ws/src/ocs2_mobile_manipulator/
src/cost/WaistReferenceCost.cpp
```

---

## 9.3 Waist reference 接收与转换

主要控制逻辑位于：

```text
fiveages_r1pro_legubiao_humble_mobile_base/
ros_ws/src/ocs2_arm_controller/
src/control/CtrlComponent.cpp
```

腰部参考 topic：

```text
/ocs2_arm_controller/waist_reference
```

消息格式：

```text
std_msgs/msg/Float64MultiArray
```

数据格式：

```text
[x, z, phi]
```

---

## 9.4 FiveAges Waist Planner

使用 FiveAges：

```text
WaistLiftingPlaner
```

其作用为：

```text
(x, z, phi)
        ↓
three-joint coordinated waist reference
```

---

## 9.5 主要脚本

```text
scripts/build_overlay.sh
scripts/start_isaac_mobile_base.sh
scripts/start_ocs2_mobile.sh
scripts/send_waist_reference.sh
scripts/source_env.sh
```

---

# 10. Robot Assets

R1 Pro 运行所需的机器人资源已经直接包含在当前仓库中，包括：

```text
USD
GLB
```

例如 Isaac Sim 的 R1 Pro 场景入口：

```text
fiveages_r1pro_legubiao_humble/
vendor/robot_usds/humanoid/Galaxea_R1/env_r1pro/empty.usd
```

当前验证版本中：

```text
empty.usd
size = 13550 bytes
type = USD crate
```

当前仓库已经将运行所需 USD / GLB 作为普通 Git 文件保存。

因此正常：

```bash
git clone <repository-url>
```

即可获得真实机器人资源文件。

当前版本 **不需要额外执行**：

```bash
git lfs pull
```

---

# 11. 当前稳定腰部配置

当前经过验证的腰部参考为：

```text
x   = 0.10
z   = 0.65
phi = 0.00
```

运行命令：

```bash
./scripts/send_waist_reference.sh 0.10 0.65 0.00
```

当前版本采用：

```text
Manual Waist Target
        ↓
(x, z, phi)
        ↓
WaistLiftingPlaner
        ↓
q1_ref q2_ref q3_ref
        ↓
WaistReferenceCost
        ↓
21D OCS2
```

当前 README 中只将：

```text
phi = 0.00
```

作为已经验证的稳定配置。

---

# 12. 当前尚未实现的功能

当前版本尚未实现：

```text
Dual-hand target
        ↓
Automatic waist target generation
        ↓
Automatic (x, z, phi)
        ↓
WaistLiftingPlaner
        ↓
WaistReferenceCost
        ↓
21D OCS2
```

目前 `(x, z, phi)` 需要由用户显式发送。

后续可以在现有稳定版本基础上加入：

```text
Left / Right EE Targets
        ↓
Whole-body geometric reasoning
        ↓
Automatic waist target
        ↓
(x, z, phi)
        ↓
Existing WaistLiftingPlaner
        ↓
Existing WaistReferenceCost
        ↓
Existing 21D OCS2
```

这样仍然能够保持：

```text
OCS2 = 唯一全身控制器
```

---

# 13. 推荐复现流程

对于新的机器，推荐按照以下顺序进行：

```text
1. Clone repository

2. 阅读 ENVIRONMENT.md

3. 配置 Ubuntu 22.04 / ROS 2 Humble / Isaac Sim 5.1

4. 构建 fixed-base baseline underlay

5. 构建 21D mobile overlay

6. Terminal 1
   start_isaac_mobile_base.sh

7. Terminal 2
   start_ocs2_mobile.sh

8. Terminal 3
   send_waist_reference.sh 0.10 0.65 0.00

9. 检查控制器日志中的：
   Waist ref x/z/phi requested=[0.100 0.650 0.000]

10. 使用左右目标球测试 Base + Waist + Dual Arms 协同运动
```

当前稳定控制结构为：

```text
Isaac Sim
    +
Galaxea R1 Pro
    +
21D OCS2
    +
Dual EE Targets
    +
WaistLiftingPlaner
    +
WaistReferenceCost
```
