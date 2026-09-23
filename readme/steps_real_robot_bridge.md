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



打开腰部，双臂，底盘话题：
source ~/galaxea/install/setup.bash
cd ~/galaxea/install/startup_config/share/startup_config/script
./robot_startup.sh boot ../sessions.d/ATCStandard/R1PROBody.d/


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





测试dry-run：
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

# 终端1
./scripts/start_real_bridge.sh

# 终端2
./scripts/start_ocs2.sh

# 终端3，可选
./scripts/monitor.sh



######################
正式启用实机运动时，用下面三个终端。
终端1：启动实机桥并开放运动
默认开启门控
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

export R1PRO_RESET_MAX_SPEED_DEG_S=10.0
export R1PRO_RESET_TIMEOUT_SEC=30.0
export R1PRO_REAL_DRY_RUN=false
export R1PRO_REAL_MOTION_ENABLED=true

./scripts/start_real_bridge.sh

#
1，显示给出取消门控：
R1PRO_REAL_BODY_HORIZONTAL_GATE_ENABLED=false \
./scripts/start_real_bridge.sh
2，显示给出取消底盘约束：
export R1PRO_DYNAMIC_BASE_REFERENCE_ENABLED=false
./scripts/start_ocs2.sh


#
终端2：启动21D三目标OCS2
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

./scripts/start_ocs2.sh
终端3：监控
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

./scripts/monitor.sh
确认监控出现：
gate=ACTIVE:ready
fsm=3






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
