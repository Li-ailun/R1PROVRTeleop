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
显示给出取消门控：
R1PRO_REAL_BODY_HORIZONTAL_GATE_ENABLED=false \
./scripts/start_real_bridge.sh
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