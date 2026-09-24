##############################################
录制指令：
cd /home/lixiang/PROJECT/R1PROVRTeleop/datasets

ros2 bag record \
-o r1pro_official_$(date +%Y%m%d_%H%M%S) \
-s mcap \
/hdas/camera_head/left_raw/image_raw_color/compressed \
/hdas/camera_wrist_left/color/image_raw/compressed \
/hdas/camera_wrist_right/color/image_raw/compressed \
/hdas/feedback_arm_left \
/hdas/feedback_arm_right \
/hdas/feedback_torso \
/hdas/feedback_chassis \
/motion_target/target_joint_state_arm_left \
/motion_target/target_joint_state_arm_right \
/motion_target/target_joint_state_torso \
/motion_target/target_speed_chassis \
/vr_pose



###
正确有线连接
+
source /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge/scripts/source_env.sh

ros2 bag play \
/home/lixiang/PROJECT/R1PROVRTeleop/datasets/r1pro_official_20260924_180823 \
--topics /hdas/camera_head/left_raw/image_raw_color/compressed \
--loop
+
rqt
###

#############################################


可视化：
###
刚才新建的是一个专门用于 rosbag 绘图分析 的 Python 虚拟环境：

/home/lixiang/PROJECT/R1PROVRTeleop/.venv_bag_plot：
###
cd /home/lixiang/PROJECT/R1PROVRTeleop

source .venv_bag_plot/bin/activate
source r1pro_vr_real_robot_bridge/scripts/source_env.sh

python3 datasets/tools/plot_r1pro_bag_topics.py \
datasets/r1pro_official_20260924_180823