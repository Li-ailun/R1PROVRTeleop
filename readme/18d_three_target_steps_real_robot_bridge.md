终端一，启动 18D 实机桥
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

R1PRO_REAL_DRY_RUN=true \
R1PRO_REAL_MOTION_ENABLED=true \
./scripts/start_real_bridge_18d.sh


终端二，启动 18D OCS2
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

./scripts/start_ocs2_18d.sh

终端三，监控
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge

./scripts/monitor.sh