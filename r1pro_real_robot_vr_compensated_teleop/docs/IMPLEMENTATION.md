# 实现说明

## 功能目标

本功能不是 OCS2 WBC。

它是在 R1 Pro 官方全身 VR 遥操基础上，解决 VR control mode 切换过程中 torso 四关节目标不连续的问题。

## Topic

官方原始 torso target：

    /motion_target/target_joint_state_torso_official

补偿后的 torso target：

    /motion_target/target_joint_state_torso

真实 torso feedback：

    /hdas/feedback_torso

VR 状态：

    /vr_pose

重点字段：

    control_mode
    need_reset_to_init

## 核心状态

    hold_seen
    total_reset_active

## HOLD

发生：

    mode 0 -> mode 2

后记录：

    hold_seen = True

## RESUME

发生：

    mode 2 -> mode 0

后利用当前实际腰部状态建立新的连续参考：

    q_offset = q_feedback - q_official_first

后续：

    q_corrected = q_official + q_offset

因此：

    q_corrected_first = q_feedback

避免恢复遥操瞬间腰部跳变。

## 两个核心代码文件

    runtime/r1pro_whole_body_mode_selector.py

保存后期整合后的 whole-body mode selector 和补偿相关逻辑。

    runtime/torso/r1pro_torso_resume_offset_bridge.py

保存独立 torso resume-offset bridge 实现。

## Session

    sessions/R1PROVRTeleop_whole_body_selector.d/

这是实机通过 robot_startup.sh 启动该功能所使用的 session。

## 原始完整源码

    orin_runtime_snapshot/

这是从 2026-08-30 Orin 备份中提取的完整：

    /home/nvidia/r1pro_vr_teleop/

源码侧快照。

用于未来追溯真实启动链和依赖关系。

## 与 WBC 的关系

本模块属于：

    实机官方 VR teleoperation
        +
    mode-switch torso compensation

以下目录属于另一条 OCS2 WBC 工作线：

    fiveages_r1pro_legubiao_humble_18d_dual_target_wbc
    fiveages_r1pro_legubiao_humble_21d_dual_target_wbc
    fiveages_r1pro_legubiao_humble_21d_three_target_wbc

不要混淆。

## 官方基线与补偿版本关系

官方原版保存在：

    official_reference/

我们的补偿实现保存在：

    runtime/
    sessions/

完整实机历史源码保存在：

    orin_runtime_snapshot/

其关系为：

    Galaxea 官方 VR teleoperation
                |
                | 官方文件保持不变
                v
    自定义 selector session
                |
                +-- 1 -> 官方原版遥操
                |
                +-- 2 -> torso resume-offset 补偿版遥操

因此 official_reference/ 不作为开发目录，只作为当时官方基线。
