###############################
ssh nvidia@192.168.123.150
#################################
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


读取Vrpos
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge
source ./scripts/source_env.sh

ros2 topic echo /vr_pose


################################
打开腰部，双臂，底盘话题：
source ~/galaxea/install/setup.bash
cd ~/galaxea/install/startup_config/share/startup_config/script
./robot_startup.sh boot ../sessions.d/ATCStandard/R1PROBody.d/




######################
遥控器拨到上上上上（且拨到别的位置，在恢复到上上上上）
source /opt/ros/humble/setup.bash
source /home/nvidia/galaxea/install/setup.bash

ros2 interface show hdas_msg/msg/ControllerSignalStamped
ros2 topic echo /controller hdas_msg/msg/ControllerSignalStamped
若显示mode5，则可以关闭遥控器，后续可以使用指令控制底盘

ros2 topic pub -r 20 \
/motion_target/target_speed_chassis \
geometry_msgs/msg/TwistStamped \
"{twist: {linear: {x: 0.05, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}}" \
--qos-reliability best_effort





####################
打开odom：
source /opt/ros/humble/setup.bash
source /home/nvidia/galaxea/install/setup.bash
source /home/nvidia/galaxea/sdk/setup.bash
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/logger/Linux-aarch64/lib

# 生成 no-LiDAR odom 配置
SRC_CFG=/home/nvidia/galaxea/sdk/localization_app/share/localization_app/config/localization_setting.yml
ODOM_CFG=/tmp/r1pro_localization_no_lidar.yml
CALIB=/home/nvidia/galaxea/sdk/startup_config/share/startup_config/calib/robot_calibration.json

cp "$SRC_CFG" "$ODOM_CFG"

sed -i -E \
's/^([[:space:]]*use_lidar:[[:space:]]*)true/\1false/' \
"$ODOM_CFG"

echo "===== ODOM CONFIG ====="
grep -nE "mode:|use_lidar:" "$ODOM_CFG"

echo "===== START ODOM ====="

ros2 launch localization_app localization.py \
  config_file:="$ODOM_CFG" \
  calibration_file:="$CALIB" \
  map_dir:=/tmp \
  output_dir:=/tmp \
  enable_log_file:=disable






######################
正式启用实机运动时，用下面三个终端。
终端1：启动实机桥并开放运动
#
默认参数：
默认启用：启用实机运动和30s内的10°/s慢速复位
R1PRO_RESET_MAX_SPEED_DEG_S=10.0
R1PRO_RESET_TIMEOUT_SEC=30.0
R1PRO_REAL_DRY_RUN=false
R1PRO_REAL_MOTION_ENABLED=true
#
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge
./scripts/start_real_bridge.sh

###
#
1，显示给出取消body水平门控：
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge
R1PRO_REAL_BODY_HORIZONTAL_GATE_ENABLED=false \
./scripts/start_real_bridge.sh
#
2，显示给出取消底盘约束但不取消body水平门控：
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge
export R1PRO_DYNAMIC_BASE_REFERENCE_ENABLED=false
./scripts/start_ocs2.sh
#
###

###
终端2：启动21D三目标OCS2
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

./scripts/start_ocs2.sh
#
显式给出录制数据的ocs：
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge
./scripts/start_ocs2_mode0_recording.sh
#
数据默认保存到：
logs/mode0_analysis/mode0_YYYYmmdd_HHMMSS.csv
###


###
终端3：监控
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

./scripts/monitor.sh
确认监控出现：
gate=ACTIVE:ready
fsm=3
###




#######
堵转1：
堵转前，torso_joint1 的 effort 随着关节前倾角增大，呈现了非常明显的上升趋势，最后稳定在约 -15 附近。
从日志中可以提取出这组代表性数据：
| 实际位置 | 约合角度 | 速度 | effort |
|---:|---:|---:|---:|
| `+0.748 rad` | `42.9°` | `-0.066 rad/s` | `-8.338` |
| `+0.808 rad` | `46.3°` | `-0.203 rad/s` | `-11.195` |
| `+0.886 rad` | `50.8°` | `-0.124 rad/s` | `-11.830` |
| `+0.933 rad` | `53.5°` | `-0.027 rad/s` | `-13.565` |
| `+0.970 rad` | `55.6°` | `-0.002 rad/s` | `-14.908` |
| `+0.973 rad` | `55.7°` | `+0.007 rad/s` | `-15.078` |
| `+0.974 rad` | `55.8°` | `约 0` | `-14.96～-14.98` |
| `+0.982 rad` | `56.3°` | `+0.002 rad/s` | `-14.982` |
| `+0.999 rad` | `57.2°` | `+0.002 rad/s` | `-14.932`，随后报告堵转 |


#########
堵转2
w1过热：
---
header:
  stamp:
    sec: 1790134484
    nanosec: 849920586
  frame_id: ''
name_id: TORSO_ERROR
errors:
- name: w1
  error_code: 8192
  error_description:
  - BOARD_OVER_TEMPERATURE
- name: w2
  error_code: 0
  error_description: []
- name: w3
  error_code: 0
  error_description: []
- name: w4
  error_code: 0
  error_description: []
---

#######
堵转3：
数据说明这次不是 VR 突然漂移，也不是 OCS2 输出了超过 8°的大跳变；主要问题是 `torso_joint1 / w1` 在前倾负载下逐渐失去跟踪能力，effort 持续升高，最终触发堵转保护。

关键数据：

- `torso_joint1` 指令最高：`0.566 rad = 32.43°`
- 实测最高：`0.560 rad = 32.07°`
- 最大单帧指令变化：`1.30°`
- 堵转前最终指令：`0.458 rad = 26.25°`
- 堵转前最终实测：`0.543 rad = 31.13°`
- 最终跟踪误差：`-0.0856 rad = -4.91°`
- effort 从约 `-5~-7` 上升到 `-15.05`
- `|effort| ≥ 12` 持续约最后 3 秒
- 实际速度接近零，说明目标要求它回程，但关节基本动不了

发展过程大致是：

```text
前倾指令逐渐增加
0.38 → 0.56 rad
        ↓
w1 effort逐渐增大
约 -5 → -13
        ↓
OCS2开始要求关节回落
0.56 → 0.46 rad
        ↓
实际关节仍停留在约0.54 rad
        ↓
误差扩大到约4.9°
effort停在约-15
        ↓
BLOCKAGE_PROTECTION
```

VR 数据没有与故障同步发生明显突变；OCS2 也没有出现几十度的关节跳变。虽然在故障前约2.2秒出现过一次 `1.30°/10 ms` 的指令变化，但远低于8°保护阈值，而且不是触发瞬间，不能作为主要原因。

因此更符合：

> 机器人前倾并伸展双臂后，腰部 `w1` 承受的静态负载过大；当 OCS2要求它从前倾姿态回程时，电机输出已经接近能力上限，实际位置无法跟随，最终由驱动器判定堵转。

这不是关节位置限位碰撞。堵转时实际只有约 `31°`，问题更像负载/力矩能力，而不是达到角度上限。

下一步最有价值的保护是针对 `torso_joint1` 增加“堵转前预警/截断”：

- effort 绝对值持续过高；
- 同时位置误差持续扩大；
- 同时实际速度接近零。

例如初步可以用：

```text
|effort_w1| > 12
且
|q_command - q_measured| > 3°
且
|velocity_w1| < 0.02 rad/s
持续 0.3～0.5 秒
```

满足后在硬件报 `BLOCKAGE_PROTECTION` 之前永久截断 OCS2。阈值还应结合更多正常摇操数据确认，尤其 effort 的单位和不同姿态下的正常峰值。



##############################################
###
实机桥打开后的默认参数：
在一个没有预先 `export R1PRO_*` 覆盖变量的新终端中，执行：

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge
./scripts/start_real_bridge.sh
```

会采用以下默认配置。

### 1. 实机运动开关

```bash
R1PRO_REAL_MOTION_ENABLED=true
R1PRO_REAL_DRY_RUN=false
```

含义：

- 允许发布真实机器人命令；
- 不是 dry-run；
- 底盘、腰部、双臂和夹爪命令会发到实机。

### 2. 复位参数

```bash
R1PRO_RESET_TOLERANCE_DEG=2.0
R1PRO_RESET_STABLE_DURATION_SEC=0.5
R1PRO_RESET_TIMEOUT_SEC=30.0
R1PRO_RESET_MAX_SPEED_DEG_S=10.0
```

含义：

- 每个上身关节距离复位目标不超过 `2°`，视为到达；
- 必须连续保持 `0.5 s`；
- 最多等待 `30 s`；
- 复位轨迹最大变化速度 `10°/s`。

复位目标仍然是：

```text
torso = [0.47, -1.12, -1.24, 0.0]

left  = [0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0]
right = [0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0]
```

### 3. 关节跳变保护

```bash
R1PRO_MAX_JOINT_STEP_DEG=8.0
```

任意一个腰部或双臂关节，相对上一帧成功发送指令变化：

```text
abs(delta_q) > 8°
```

将触发最高优先级永久截断：

- 整帧18关节命令拒绝；
- 底盘清零；
- 上身实测位置 HOLD；
- FSM=2；
- 终止 OCS2；
- 必须人工重启恢复。

恰好 `8.0°` 允许，超过才截断。

### 4. OCS2重新初始化

```bash
R1PRO_OCS_REARM_SETTLE_SEC=0.0
R1PRO_VR_TARGET_READY_DELAY_SEC=0.5
```

含义：

- OCS2没有固定额外延迟；
- mode0重新锚定后，VR目标稳定等待 `0.5 s`；
- 之后仍要等待新 OCS2 session 的第一帧安全指令才能开放实机命令。

### 5. Body水平单轴门控

```bash
R1PRO_REAL_BODY_HORIZONTAL_GATE_ENABLED=true
R1PRO_REAL_BODY_GATE_WINDOW_SEC=0.15
R1PRO_REAL_BODY_GATE_ACTIVATION_M=0.008
R1PRO_REAL_BODY_GATE_ENTER_RATIO=1.5
R1PRO_REAL_BODY_GATE_HOLD_RATIO=1.2
R1PRO_REAL_BODY_GATE_RELEASE_M=0.003
```

含义：

- 默认开启水平单轴门控；
- 使用 `0.15 s` 位移窗口；
- 主方向累计位移达到 `8 mm` 才激活；
- 主轴相对次轴比例至少 `1.5` 才进入；
- 已进入时比例不低于 `1.2` 就保持；
- 位移降到 `3 mm` 以下释放为静止。

门控只处理 BodyTarget 的水平 X/Y输入，不修改手柄和头盔原始姿态映射。

### 6. 底盘近零命令迟滞

```bash
R1PRO_BASE_RELEASE_LINEAR_MPS=0.04
R1PRO_BASE_RELEASE_ANGULAR_RPS=0.08
R1PRO_BASE_RELEASE_DURATION_SEC=0.10

R1PRO_BASE_STOP_LINEAR_MPS=0.02
R1PRO_BASE_STOP_ANGULAR_RPS=0.04
R1PRO_BASE_STOP_DURATION_SEC=0.15
```

底盘从静止释放，需要：

```text
线速度 ≥ 0.04 m/s
或
角速度 ≥ 0.08 rad/s
```

持续 `0.10 s`。

重新判定停止，需要：

```text
线速度 ≤ 0.02 m/s
且
角速度 ≤ 0.04 rad/s
```

持续 `0.15 s`。

### 7. Body到base_link补偿

```bash
R1PRO_COMPENSATE_BODY_TO_BASE=false
R1PRO_BODY_TO_BASE_X=0.046
R1PRO_BODY_TO_BASE_Y=0.0
```

默认不启用约46 mm的几何补偿，因此直接使用：

```text
/localization/odom_results
odom → body
```

作为 OCS2 的 `x/y/yaw`。

如果以后显式启用，才会使用：

```text
body_to_base_x = 0.046 m
body_to_base_y = 0.0 m
```

### 8. 夹爪参数

```bash
R1PRO_GRIPPER_CLOSED_THRESHOLD=50.0
R1PRO_GRIPPER_OPEN_THRESHOLD=50.0
R1PRO_GRIPPER_CLOSED_TARGET=0.0
R1PRO_GRIPPER_OPEN_TARGET=100.0
R1PRO_GRIPPER_FEEDBACK_TIMEOUT_SEC=0.25
R1PRO_GRIPPER_COMMAND_RATE_HZ=30.0
R1PRO_GRIPPER_COMMAND_TIMEOUT_SEC=3.0
```

判断和命令：

```text
反馈 < 50 → 当前闭合
反馈 > 50 → 当前张开

闭合目标 = 0
张开目标 = 100
发布频率 = 30 Hz
```

反馈超过 `0.25 s` 未更新视为陈旧；单次夹爪动作最多持续 `3 s`。

### 9. 安全历史

```bash
R1PRO_SAFETY_HISTORY_SEC=10.0
```

永久截断时保存故障前约10秒的数据，目录为：

```text
r1pro_vr_real_robot_bridge/logs/safety
```

### 10. ROS与源码路径

```bash
ROS_DOMAIN_ID=0
ROS_LOCALHOST_ONLY=0

R1PRO_WBC_ROOT=
/home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc

R1PRO_VR_ISAAC_BRIDGE=
/home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_isaac_target_bridge

R1PRO_VR_ROS_OVERLAY=
/home/lixiang/PROJECT/R1PROVRTeleop/r1pro_ros_ws/install/setup.bash
```

因此ROS2通信不限制在本机，并使用统一真源的21D WBC。

### 11. 启动的四个节点

该命令会启动：

```text
r1pro_real_bridge.state_adapter
r1pro_real_bridge.command_adapter
r1pro_real_bridge.vr_target_bridge
r1pro_real_bridge.gripper_adapter
```

它不会启动：

- OCS2控制器；
- Isaac Sim；
- localization；
- Navigation；
- LiDAR。

OCS2仍需单独运行：

```bash
./scripts/start_ocs2.sh
```

### 12. 启动前强制检查的话题

以下话题任意一个没有 publisher，实机桥都会拒绝启动：

```text
/localization/odom_results
/hdas/feedback_torso
/hdas/feedback_arm_left
/hdas/feedback_arm_right
/hdas/feedback_gripper_left
/hdas/feedback_gripper_right
/hdas/feedback_status_torso
/hdas/feedback_status_arm_left
/hdas/feedback_status_arm_right
```

注意：配置使用 `:=`，所以如果当前终端已经 `export` 了同名变量，环境变量会覆盖上述默认值。新终端直接启动时，才会完整采用这里列出的默认配置。