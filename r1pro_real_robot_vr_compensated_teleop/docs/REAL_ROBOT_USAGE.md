# R1 Pro 实机 VR 补偿摇操使用方法

## 1. 实机代码位置

机器人上我们自己的内容位于：

    /home/nvidia/r1pro_vr_teleop/

主要结构：

    /home/nvidia/r1pro_vr_teleop/
    ├── r1pro_whole_body_mode_selector.py
    ├── torso/
    │   └── r1pro_torso_resume_offset_bridge.py
    ├── sessions/
    │   └── R1PROVRTeleop_whole_body_selector.d/
    └── backups/

Galaxea 官方目录保持原样，没有修改和移动。

## 2. 启动机器人

进入：

    cd /home/nvidia/galaxea/install/startup_config/share/startup_config/script/

启动：

    ./robot_startup.sh boot \
    ../../../../../../r1pro_vr_teleop/sessions/R1PROVRTeleop_whole_body_selector.d/

等待约 15 秒。

## 3. 进入 VR 遥操 tmux

执行：

    tmux attach -t vrteleop

如果没有直接进入 vr_teleoperation 窗口：

    Ctrl+b
    w

然后选择：

    vr_teleoperation

## 4. 选择遥操模式

启动菜单：

    1 = 原版全身 VR 遥操
    2 = 补偿版全身 VR 遥操

正常使用补偿功能时选择：

    2

## 5. 补偿版行为

    mode 0
        正常全身 VR 遥操

    mode 2
        暂停 / HOLD

    mode 2 -> mode 0
        从 HOLD 恢复 VR 遥操。

恢复时腰部不会重新跳回初始参考位置。

系统根据当前实际腰部位置与恢复后的第一帧官方目标计算 offset：

    offset = feedback - official_first

后续：

    corrected = official + offset

因此恢复第一帧：

    corrected_first = feedback

实现腰部四关节连续恢复。

## 6. Total Reset

当：

    need_reset_to_init = true

时属于整机初始化复位。

此时 bypass 普通 resume offset 逻辑，避免旧 offset 影响回零。

## 7. 正确结束方式

结束使用前先切换到：

    mode 2 / HOLD

然后退出遥操。

最后关闭 tmux：

    tmux kill-server

不要在机器人仍处于正常遥操运动状态时直接杀掉 tmux。
