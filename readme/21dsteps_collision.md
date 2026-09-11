端 1，启动 Isaac Sim：
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc_collision
./scripts/start_isaac_mobile_base.sh
等待机器人、地面和三个目标加载完成。
终端 2，启动 21D 三目标 OCS2：
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc_collision
./scripts/start_ocs2_mobile.sh
看到以下输出后即可操作：
[PASS] BODY_TRACKING is active; drag LeftTarget, RightTarget, or BodyTarget now
终端 3，可选监控：
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_21d_three_target_wbc_collision
./scripts/monitor_21d_sphere_test.sh


Isaac 中：
LeftTarget   左手目标
RightTarget  右手目标
BodyTarget   torso_link4 目标

W  平移
E  旋转
F  聚焦
当前碰撞约束仍未启用，这一版首先用于检查和设计碰撞体积。