##############################################

###
正确有线连接
+
source /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_vr_real_robot_bridge/scripts/source_env.sh

ros2 bag play \
/home/lixiang/PROJECT/R1PROVRTeleop/datasets/r1pro_official_20260924_105734 \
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

python datasets/tools/plot_r1pro_bag_curves.py \
datasets/r1pro_official_20260924_105734