终端 1：启动 Isaac
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base

./scripts/start_isaac_mobile_base.sh
等待机器人、地面和左右目标球加载完成。
终端 2：启动 21D OCS2
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base

./scripts/start_ocs2_mobile.sh
当前脚本会自动：
启动双球桥
→ 启动 21D 控制器
→ 等待 controller active
→ 切换到 FSM=3
→ 开放双球控制
看到下面信息后即可操作：
[PASS] OCS2 is active; drag either Isaac sphere now
终端 3：监视参与度
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base

./scripts/monitor_21d_sphere_test.sh
它会显示：
底盘 x/y/yaw
torso 关节变化
左臂关节变化
右臂关节变化
左右末端位置误差
左右末端姿态误差
在 Isaac 中：
选择 LeftTarget 或 RightTarget
W：平移
E：旋转
F：聚焦目标
建议本轮测试：
1. 两个球一起向前移动约 2–5 cm。
2. 保持两球高度、间距和姿态基本不变。
3. 观察监视器中的 torso_joint1/2/3。
4. 比较 joint2/3 是否比修改前参与更多。