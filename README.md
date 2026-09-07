# R1 Pro VR Teleoperation with OCS2

本项目用于 **Galaxea R1 Pro** 机器人在 Isaac Sim 中进行双臂 / 腰部 / 移动底盘统一控制，并基于 **OCS2 MPC** 实现全身运动优化。

当前仓库包含：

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

当前 OCS2 状态 / 控制维度为 21D：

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

---

# 2. 腰部参考控制

当前腰部使用 FiveAges 原始 `WaistLiftingPlaner`。

输入不是直接的关节角，而是：

```text
(x, z, phi)
```

其中：

```text
x    腰部上端在前后方向的目标位置
z    腰部上端目标高度
phi  腰部上端 / 上半身平面俯仰方向
```

流程为：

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

它只生成：

```text
q1_ref
q2_ref
q3_ref
```

作为 OCS2 中的腰部软参考。

最终控制权始终属于原来的 **21D OCS2**。

---

# 3. 环境

当前验证环境：

```text
Ubuntu 22.04
ROS 2 Humble
Isaac Sim
OCS2
Galaxea R1 Pro
```

ROS2 运行时使用：

```bash
ROS_LOCALHOST_ONLY=1
ROS_DOMAIN_ID=87
```

---

# 4. 构建

进入移动底盘工程：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
```

构建 overlay：

```bash
./scripts/build_overlay.sh
```

---

# 5. 运行

当前稳定版本采用 **三个终端**。

## Terminal 1：启动 Isaac Sim

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/start_isaac_mobile_base.sh
```

启动后会加载：

* Galaxea R1 Pro
* 移动底盘
* 双臂
* 腰部
* OCS2 双末端目标球

---

## Terminal 2：启动 21D OCS2

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/start_ocs2_mobile.sh
```

此时系统运行的是：

```text
Base 3D
+
Torso 4D
+
Left Arm 7D
+
Right Arm 7D
=
21D OCS2
```

此时虽然腰部参考功能已经加载，但**还没有设置有效的腰部参考目标**。

因此在发送第三步命令之前：

```text
原始 21D OCS2 正常工作
WaistReferenceCost 尚未激活有效参考
```

---

## Terminal 3：发送腰部 `(x, z, phi)` 参考

打开第三个终端：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base

set +u
source /opt/ros/humble/setup.bash
source ros_ws/install/setup.bash

export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=87

ros2 topic pub --once \
  /ocs2_arm_controller/waist_reference \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.10, 0.65, 0.0]}"
```

示例：

```text
x   = 0.10 m
z   = 0.65 m
phi = 0.0 rad
```

对应的 FiveAges planner 会计算协调腰部关节目标。

当前已经验证过的一个结果为：

```text
requested = [0.100, 0.650, 0.000]

q_ref ≈
[0.405, -0.480, 0.075]
```

之后该参考会作为软约束进入原来的 21D OCS2。

---

# 6. 三步快速启动

如果已经完成构建，只需要以下三个步骤。

### 1. Isaac

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/start_isaac_mobile_base.sh
```

### 2. OCS2

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/start_ocs2_mobile.sh
```

### 3. Waist Reference

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base

set +u
source /opt/ros/humble/setup.bash
source ros_ws/install/setup.bash

export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=87

ros2 topic pub --once \
  /ocs2_arm_controller/waist_reference \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.10, 0.65, 0.0]}"
```

---

# 7. 当前控制链路

```text
Left EE Target Sphere
          │
          ├──────────────┐
          │              │
Right EE Target Sphere   │
          │              │
          └──────┬───────┘
                 │
                 │
(x, z, phi) Waist Reference
                 │
                 ↓
        WaistLiftingPlaner
                 │
                 ↓
       q1_ref q2_ref q3_ref
                 │
                 ↓
       WaistReferenceCost
                 │
                 ↓
        ┌─────────────────┐
        │    21D OCS2     │
        └─────────────────┘
                 │
       ┌─────────┼──────────┐
       ↓         ↓          ↓
     Base      Waist      Arms
      3D        4D        14D
```

---

# 8. 关键源码

移动底盘 OCS2：

```text
fiveages_r1pro_legubiao_humble_mobile_base/
```

腰部参考 cost：

```text
ros_ws/src/ocs2_mobile_manipulator/
    include/ocs2_mobile_manipulator/cost/WaistReferenceCost.h

ros_ws/src/ocs2_mobile_manipulator/
    src/cost/WaistReferenceCost.cpp
```

FiveAges 腰部规划器：

```text
WaistLiftingPlaner
```

主要启动脚本：

```text
scripts/start_isaac_mobile_base.sh
scripts/start_ocs2_mobile.sh
scripts/send_waist_reference.sh
scripts/build_overlay.sh
```

---

# 9. 当前版本说明

当前稳定版本采用：

```text
手动指定 (x, z, phi)
        ↓
WaistLiftingPlaner
        ↓
WaistReferenceCost
        ↓
21D OCS2
```

当前版本**尚未实现**：

```text
双手目标
    ↓
自动推理 / 优化 (x, z, phi)
    ↓
自动腰部姿态规划
```

因此腰部参考目前需要由用户显式给定。

后续可以在当前稳定版本基础上进一步实现：

```text
Dual-hand target
       ↓
Automatic waist target generation
       ↓
(x, z, phi)
       ↓
Existing WaistLiftingPlaner
       ↓
Existing WaistReferenceCost
       ↓
21D OCS2
```

这样可以继续保持 OCS2 为唯一的全身控制器。
