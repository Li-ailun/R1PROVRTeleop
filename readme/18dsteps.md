18D 基准使用旧目录，不包含底盘联合解算。

终端 1：启动 Isaac

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble

./scripts/start_isaac_r1pro.sh
```

等待机器人、地面和左右目标球显示。

终端 2：启动 18D OCS2

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble

./scripts/start_ocs2_isaac.sh
```

终端 3：切换到 OCS2 模式

```bash
source /opt/ros/humble/setup.bash
source /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble/ros_ws/install/setup.bash

export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=87

ros2 topic pub --rate 10 --times 10 \
/fsm_command std_msgs/msg/Int32 "{data: 3}"
```

确认状态：

```bash
ros2 topic echo --once /fsm_state
```

应看到：

```text
data: 3
```

随后在 Isaac 中操作：

```text
选择 LeftTarget 或 RightTarget
W：移动末端目标
E：旋转末端目标
F：聚焦目标球
```

第一次建议只移动约 1 cm。

检查末端位姿：

```bash
ros2 topic echo --once /left_current_pose
ros2 topic echo --once /right_current_pose
```

检查 18D 命令：

```bash
ros2 topic echo --once /isaac/joint_command
```

其中应包含：

```text
torso_joint1..4
left_joint1..7
right_joint1..7
```

回到 HOLD：

```bash
ros2 topic pub --rate 10 --times 10 \
/fsm_command std_msgs/msg/Int32 "{data: 2}"
```

18D 基准只联合解算：

```text
腰部 4D + 双臂 14D
```

底盘不会参与 OCS2 解算。