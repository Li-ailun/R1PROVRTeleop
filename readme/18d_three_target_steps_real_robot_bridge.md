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


终端一，启动 18D 实机桥
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

R1PRO_REAL_DRY_RUN=false \
R1PRO_REAL_MOTION_ENABLED=true \
./scripts/start_real_bridge_18d.sh


终端二，启动 18D OCS2
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

./scripts/start_ocs2_18d.sh

终端三，监控
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

./scripts/monitor.sh