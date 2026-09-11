终端 1：启动 Isaac
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_18d_dual_target_wbc

./scripts/start_isaac_r1pro.sh
等待机器人、地面和两个目标球加载完成。
目标球位置：
/World/OCS2Targets/LeftTarget
/World/OCS2Targets/RightTarget
终端 2：启动 18D OCS2
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_18d_dual_target_wbc

./scripts/start_ocs2_isaac.sh
脚本会自动执行：
启动双球 ROS bridge
→ 启动 18D OCS2 controller
→ 等待 controller active
→ 切换 FSM=3
→ 开放双球控制
看到下面信息即可操作：
[PASS] fsm_state=3; fixed-base dual-sphere control is active
[PASS] OCS2 is active; drag either Isaac sphere now
第一次如果没有 CppAD 缓存，启动时间会明显更长，脚本最长等待 600 秒；后续启动默认等待 90 秒。
终端 3：监视 18D 参与度
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble

./scripts/monitor_18d_sphere_test.sh
它会每秒输出：
torso_joint1~4 相对启动时的变化
left_joint1~7 相对变化
right_joint1~7 相对变化
左右末端位置误差
左右末端姿态误差
18D 是 fixed-base，因此监视器不显示底盘状态。