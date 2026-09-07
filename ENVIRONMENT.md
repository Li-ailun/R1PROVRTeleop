# R1PROVRTeleop 运行环境（已验证机器快照版）

本文件记录当前已经成功运行 `R1PROVRTeleop` 的机器环境，目标是用于后续复现
R1 Pro + Isaac Sim + ROS 2 Humble + FiveAges/OCS2 的 18D / 21D 控制链路。

项目根目录：

```text
/home/lixiang/PROJECT/R1PROVRTeleop
```

当前 GitHub 开发分支环境采集时：

```text
branch: main
commit: 47fac5334dad43d976ac1f8b49b9b49dbddace3b
```

> 注意：下面区分“项目关键兼容约束”和“当前机器硬件/软件精确版本”。
> RTX 3090、i9-14900K 等是已验证机器配置，不应理解为项目硬性最低要求。

---

# 1. 操作系统

当前已验证：

```text
Ubuntu 22.04.5 LTS (Jammy Jellyfish)
Architecture: x86_64
Kernel: 6.8.0-124-generic
```

项目复现建议优先保持：

```text
Ubuntu 22.04 + ROS 2 Humble
```

不建议一开始直接换成：

```text
Ubuntu 24.04
ROS 2 Jazzy
```

---

# 2. 当前机器硬件

## CPU

```text
Intel Core i9-14900K
24 cores
32 logical CPUs
```

## Memory

```text
约 93 GiB RAM
2 GiB swap
```

## GPU

```text
NVIDIA GeForce RTX 3090
VRAM: 24576 MiB
NVIDIA Driver: 580.173.02
```

`nvidia-smi` 当前显示：

```text
CUDA Version: 13.0
```

这里的 CUDA Version 表示 NVIDIA 驱动报告的 CUDA 兼容能力，不等同于系统
CUDA Toolkit 的实际安装版本。

---

# 3. CUDA

系统 CUDA：

```text
/usr/local/cuda -> /usr/local/cuda-13.1
CUDA SDK: 13.1.20251125
NVCC: 13.1.80
```

当前普通 shell 中：

```bash
command -v nvcc
```

无输出。

但以下路径存在且可正常运行：

```bash
/usr/local/cuda/bin/nvcc --version
```

结果：

```text
Cuda compilation tools, release 13.1, V13.1.80
```

因此当前机器状态是：

```text
CUDA Toolkit 13.1 已安装
但 /usr/local/cuda/bin 未加入当前 shell PATH
```

当前项目已经可以在这种状态下正常工作，因此：

```text
nvcc 必须全局进入 PATH
```

不是当前 R1PROVRTeleop 运行的硬性要求。

---

# 4. ROS 2 Humble

ROS 安装位置：

```text
/opt/ros/humble
```

验证：

```bash
source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"
```

结果：

```text
humble
```

核心版本：

```text
ros-humble-desktop                  0.10.0-1jammy.20260423.142311
ros-humble-ros-base                 0.10.0-1jammy.20260423.142225
ros-humble-controller-manager       2.54.0-1jammy.20260804.205225
ros-humble-ros2-control             2.54.0-1jammy.20260804.213423
ros-humble-ros2-controllers         2.53.3-1jammy.20260804.212633
ros-humble-robot-state-publisher    3.0.3-2jammy.20260422.081354
ros-humble-xacro                    2.1.1-1jammy.20260304.195513
```

---

# 5. ROS middleware / DDS

当前使用：

```text
RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

版本：

```text
ros-humble-fastrtps
2.6.11-1jammy.20260304.200925

ros-humble-rmw-fastrtps-cpp
6.2.10-1jammy.20260414.141625
```

21D 实验的固定配置来自：

```text
fiveages_r1pro_legubiao_humble_mobile_base/config/experiment.env
```

其中：

```bash
ROS_DOMAIN_ID=87
ROS_LOCALHOST_ONLY=1
```

项目还强制：

```text
RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

因此正式运行时建议保持：

```bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

注意：

单独 source：

```bash
source /opt/ros/humble/setup.bash
```

之后可能看到：

```text
ROS_DOMAIN_ID 未设置
ROS_LOCALHOST_ONLY=0
```

这是普通 ROS shell 状态，不是 21D 项目的最终运行配置。

项目脚本会读取：

```text
config/experiment.env
```

恢复：

```text
ROS_DOMAIN_ID=87
ROS_LOCALHOST_ONLY=1
```

---

# 6. System Python（ROS 侧）

系统 Python：

```text
Executable: /usr/bin/python3
Python: 3.10.12
GCC: 11.4.0
Prefix: /usr
```

ROS Python 包已经实际验证：

```text
rclpy     PASS
numpy     PASS
yaml      PASS
pinocchio PASS
```

实际路径示例：

```text
rclpy:
/opt/ros/humble/local/lib/python3.10/dist-packages/rclpy/

pinocchio:
/opt/ros/humble/lib/python3.10/site-packages/pinocchio/
```

ROS 侧 Python 用于：

```text
ROS bridge
rclpy scripts
monitor scripts
target bridge
waist publisher
ros2 helper utilities
```

---

# 7. Isaac Sim Python（必须与 ROS Python 分开）

Isaac Python：

```text
/home/lixiang/miniconda3/envs/isaaclab/bin/python
```

版本：

```text
Python 3.11.15
```

Isaac Sim：

```text
isaacsim 5.1.0.0
```

安装位置：

```text
/home/lixiang/miniconda3/envs/isaaclab/lib/python3.11/site-packages
```

Isaac 相关包均为：

```text
5.1.0.0
```

例如：

```text
isaacsim
isaacsim-app
isaacsim-core
isaacsim-gui
isaacsim-kernel
isaacsim-robot
isaacsim-ros2
isaacsim-sensor
isaacsim-utils
```

---

# 8. IsaacLab

当前 IsaacLab：

```text
isaaclab 0.54.4
```

其他相关版本：

```text
isaaclab_assets   0.2.4
isaaclab_contrib  0.0.2
isaaclab_mimic    1.0.16
isaaclab_rl       0.5.2
isaaclab_tasks    0.11.16
```

IsaacLab Git commit：

```text
b4c321024792976150ca55fddb26fa34480d974e
```

采集时 IsaacLab 工作区存在：

```text
?? arms_ros2_control
```

因此该 commit 用于记录来源版本，但当前工作树不是完全 clean。

---

# 9. Isaac 环境主要 Python 包

当前 Isaac conda 环境：

```text
numpy          1.26.0
torch          2.7.0+cu128
torchvision    0.22.0+cu128
cuda-toolkit   13.0.2
```

需要注意三套 CUDA 信息不能混为一谈：

```text
NVIDIA driver nvidia-smi:
CUDA compatibility = 13.0

System CUDA Toolkit:
/usr/local/cuda-13.1
nvcc 13.1.80

Isaac conda env:
cuda-toolkit 13.0.2
PyTorch cu128
```

当前项目已经在这种组合下正常运行。

因此不要简单写成：

```text
项目必须使用 CUDA 13.1
```

更准确的要求是：

```text
NVIDIA 驱动必须兼容 Isaac Sim 5.1，
Isaac 的 Python/Kit 环境保持当前安装方式，
ROS Python 与 Isaac Python 不混用。
```

---

# 10. Isaac ROS 2 bridge

确认存在：

```text
/home/lixiang/miniconda3/envs/isaaclab/lib/python3.11/site-packages/
isaacsim/exts/isaacsim.ros2.bridge/humble/lib
```

项目启动脚本会把它加入：

```bash
LD_LIBRARY_PATH
```

并且在启动 Isaac Python 前执行：

```bash
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
```

原因是：

```text
ROS Humble Python = 3.10
Isaac Python      = 3.11
```

二者不能直接共用 Python overlay。

---

# 11. 编译工具链

已验证：

```text
gcc       11.4.0
g++       11.4.0
CMake     3.22.1
GNU Make  4.3
Git       2.34.1
```

colcon 主要版本：

```text
colcon-core               0.21.0
colcon-cmake              0.2.30
colcon-ros                0.5.0
colcon-package-selection  0.2.10
colcon-parallel-executor  0.3.0
colcon-python-setup-py    0.2.9
colcon-output             0.2.14
```

当前成功机器没有依赖 Ninja 作为主要构建入口。

---

# 12. 核心 C++ / 数学库

当前机器：

```text
Eigen:
libeigen3-dev 3.4.0-2ubuntu2

Boost:
libboost-all-dev 1.74.0.3ubuntu7

Assimp:
libassimp-dev 5.2.2~ds0-1

OctoMap:
liboctomap-dev 1.9.7+dfsg-3
```

---

# 13. Pinocchio

ROS Pinocchio：

```text
ros-humble-pinocchio
4.0.0-2jammy.20260606.100000
```

Python：

```text
version = 4.0.0
```

CMake：

```text
/opt/ros/humble/lib/x86_64-linux-gnu/cmake/pinocchio/pinocchioConfig.cmake
```

因此当前工程应优先使用：

```text
ROS Humble 自带 Pinocchio
```

不要另外在：

```text
/usr/local
```

安装一套不同版本 Pinocchio 抢占 CMake / ABI。

---

# 14. 工程依赖包

21D mobile workspace 中主要 ROS package：

```text
ocs2_arm_controller
ocs2_mobile_manipulator
```

其 `package.xml` 直接依赖包括：

```text
ament_cmake
ament_index_cpp
arms_controller_common
arms_ros2_control_msgs
arms_target_manager
controller_interface
controller_manager
force_torque_sensor_broadcaster
geometry_msgs
joint_state_broadcaster
nav_msgs
ocs2_controller_common
ocs2_ddp
ocs2_mobile_manipulator
ocs2_self_collision
ocs2_sqp
pluginlib
robot_common_launch
std_msgs
tf2_geometry_msgs
tf2_ros
```

其中一部分不是 apt/rosdep 公共包，而来自仓库自己的 baseline/vendor underlay。

---

# 15. rosdep 特殊说明

执行：

```bash
rosdep check --from-paths ros_ws/src --ignore-src
```

会看到：

```text
Cannot locate rosdep definition for [ocs2_self_collision]
Cannot locate rosdep definition for [arms_ros2_control_msgs]
```

但同时：

```text
All system dependencies have been satisfied
```

原因：

```text
ocs2_self_collision
arms_ros2_control_msgs
```

由当前工程的 validated baseline/vendor 提供，而不是公共 rosdep 数据库安装。

因此不能看到这两条 warning 就误认为项目缺包。

---

# 16. Fixed-base underlay + Mobile overlay

21D mobile 不是独立 workspace。

## 固定底盘 underlay

```text
/home/lixiang/PROJECT/R1PROVRTeleop/
fiveages_r1pro_legubiao_humble
```

必须存在：

```text
fiveages_r1pro_legubiao_humble/ros_ws/install/setup.bash
```

## 21D mobile overlay

```text
/home/lixiang/PROJECT/R1PROVRTeleop/
fiveages_r1pro_legubiao_humble_mobile_base
```

必须存在：

```text
fiveages_r1pro_legubiao_humble_mobile_base/ros_ws/install/setup.bash
```

当前机器两者均已验证 `[PASS]`。

正确 source 顺序：

```bash
source /opt/ros/humble/setup.bash
source /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble/ros_ws/install/setup.bash
source /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base/ros_ws/install/setup.bash
```

当前验证：

```bash
ros2 pkg prefix ocs2_arm_controller
```

得到：

```text
/home/lixiang/PROJECT/R1PROVRTeleop/
fiveages_r1pro_legubiao_humble_mobile_base/
ros_ws/install/ocs2_arm_controller
```

说明 overlay 顺序正确。

---

# 17. 动态库验证

在没有 source underlay/overlay 的情况下直接 `ldd`，可能看到部分：

```text
not found
```

这不是正确的运行环境检查方法。

当前第二版环境采集已经实际确认：

```bash
source /opt/ros/humble/setup.bash
source fixed-base/ros_ws/install/setup.bash
source mobile/ros_ws/install/setup.bash

ldd libocs2_arm_controller.so
```

结果：

```text
[PASS] no unresolved libraries in sourced environment
```

说明当前 OCS2 运行时动态库闭包完整。

---

# 18. 21D overlay 构建方式

进入：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
```

构建：

```bash
./scripts/build_overlay.sh
```

该脚本实际执行：

```bash
source /opt/ros/humble/setup.bash
source "$R1PRO_BASELINE_ROOT/ros_ws/install/setup.bash"

colcon build \
  --symlink-install \
  --event-handlers console_cohesion+ \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=OFF
```

如果 fixed-base underlay 未构建，脚本会直接退出。

---

# 19. CppAD 运行时缓存

当前 21D CppAD cache：

```text
fiveages_r1pro_legubiao_humble_mobile_base/
cache/ocs2/galaxea_r1pro_omni/
```

当前已经存在：

```text
dynamics_flow_map/cppad_generated/dynamics_flow_map_lib.so

dynamics_guard_surfaces/cppad_generated/
dynamics_guard_surfaces_lib.so

dynamics_jump_map/cppad_generated/
dynamics_jump_map_lib.so
```

这些是本机生成缓存：

```text
不应该提交 Git
```

clean clone 第一次启动：

```text
没有 cache
    ↓
自动 recompile CppAD libraries
    ↓
之后重复启动直接复用
```

---

# 20. Shared USD

当前入口：

```text
/home/lixiang/PROJECT/R1PROVRTeleop/
fiveages_r1pro_legubiao_humble/
vendor/robot_usds/humanoid/Galaxea_R1/env_r1pro/empty.usd
```

当前 SHA256：

```text
a4ea92afb98ea5f066faa2b557ccfc6f49bc7f68d5b78fdc7b8b11cdd0afcf75
```

21D mobile 运行依赖 fixed-base 目录中的共享 USD，因此：

```text
不能只复制 mobile_base 目录
```

而漏掉 fixed-base 中的：

```text
vendor/robot_usds/
```

---

# 21. 实验固定环境变量

`config/experiment.env` 当前内容关键项：

```bash
R1PRO_BASELINE_ROOT=/home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble

R1PRO_SHARED_USD_REL=vendor/robot_usds/humanoid/Galaxea_R1/env_r1pro/empty.usd

R1PRO_USD_CLOSURE_REL=docs/USD_RUNTIME_CLOSURE.txt

ROS_DOMAIN_ID=87

ROS_LOCALHOST_ONLY=1
```

其中：

```text
ROS_LOCALHOST_ONLY=1
```

是安全边界，用于防止实验 DDS 流量暴露到 LAN 上其他机器人。

---

# 22. 当前正式运行三步

## Terminal 1：Isaac Sim

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/start_isaac_mobile_base.sh
```

启动流程：

```text
experiment.env
    ↓
ROS Humble Python 3.10 bridge
    ↓
UDP base pose bridge
    ↓
清理 ROS Python overlay
    ↓
Isaac Python 3.11
    ↓
Isaac Sim 5.1
```

---

## Terminal 2：21D OCS2

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
./scripts/start_ocs2_mobile.sh
```

启动前会检查：

```text
fixed-base underlay
mobile overlay
ocs2_arm_controller prefix
/r1pro/odom publisher
/cmd_vel Isaac subscriber
CppAD cache
controller active
```

---

## Terminal 3：腰部参考

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base

set +u
source /opt/ros/humble/setup.bash
source ros_ws/install/setup.bash

export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ros2 topic pub --once \
  /ocs2_arm_controller/waist_reference \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.10, 0.65, 0.0]}"
```

---

# 23. 当前腰部控制链

```text
(x,z,phi)
     ↓
FiveAges WaistLiftingPlaner
     ↓
q1_ref / q2_ref / q3_ref
     ↓
WaistReferenceCost
     ↓
21D OCS2
     ↓
base + torso + dual arms
```

没有第二套腰部控制器直接发送 joint command。

---

# 24. 环境验收

新机器至少需要确认：

```text
[PASS] Ubuntu 22.04 / x86_64
[PASS] ROS 2 Humble
[PASS] /opt/ros/humble/setup.bash
[PASS] rmw_fastrtps_cpp
[PASS] fixed-base underlay build
[PASS] mobile overlay build
[PASS] Isaac Python 3.11
[PASS] isaacsim 5.1.0.0
[PASS] Isaac Humble ROS bridge
[PASS] shared USD
[PASS] sourced environment 下 OCS2 .so 无 unresolved dependency
```

运行 Isaac 后：

```text
[PASS] /r1pro/odom publisher
[PASS] /cmd_vel subscriber
```

运行 OCS2 后：

```text
[PASS] ocs2_arm_controller active
[PASS] waist_reference subscriber
```

---

# 25. 关于本次环境采集中的 Runtime Graph

本次环境快照采集时 Isaac / OCS2 没有正式运行，因此：

```bash
ros2 node list
```

没有看到完整运行节点。

`ros2 control list_controllers` 最终提示 controller manager service 不可用，
也是因为当时 OCS2 controller manager 没有启动。

这不属于环境缺失。

要验证 runtime graph，请先按三步启动中的：

```text
Terminal 1
Terminal 2
```

启动 Isaac 和 OCS2，再执行：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base
source ./scripts/source_env.sh

ros2 node list
ros2 topic list -t
ros2 control list_controllers
```

---

# 26. 不建议的操作

不要：

```text
1. 直接用 ROS 2 Jazzy 替换 Humble
2. 直接用 Ubuntu 24.04 替换 22.04
3. 把 ROS Python 3.10 PYTHONPATH 塞进 Isaac Python 3.11
4. 用 /usr/bin/python3 直接启动 Isaac runtime
5. 重新安装另一套 Pinocchio 覆盖 ROS Pinocchio
6. 在没有 source fixed underlay 的情况下判断 OCS2 动态库缺失
7. 把 cache/build/install/log 提交到 Git
8. 把 raw environment_snapshot 直接公开上传
```

---

# 27. 建议公开到仓库的环境文件

建议公开：

```text
README.md
ENVIRONMENT.md
VALIDATED_ENVIRONMENT.txt
collect_r1pro_environment.sh
```

不建议公开：

```text
environment_snapshot_*.txt
```

因为 raw snapshot 可能包含：

```text
本机用户名
hostname
绝对 home 路径
运行进程
VPN 进程
其他本机环境变量
```

本 `ENVIRONMENT.md` 已经把复现所需信息抽取出来，适合公开。
