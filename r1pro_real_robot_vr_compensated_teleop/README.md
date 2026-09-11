# R1 Pro Real-Robot VR Compensated Teleoperation

R1 Pro 实机 VR 补偿摇操功能封档。

本模块完整保存：

    1. 实机运行所需的核心补偿代码
    2. R1PROVRTeleop_whole_body_selector session
    3. 2026-08-30 Orin 上 r1pro_vr_teleop 的完整源码快照
    4. 已验证成功的历史关键版本
    5. torso continuity rosbag 分析工具
    6. 实机启动与退出说明
    7. 源文件来源与 SHA256 校验信息

核心功能：

    mode 0
        正常全身 VR 遥操

    mode 2
        HOLD

    mode 2 -> mode 0
        对 torso 四关节执行 resume-offset compensation，
        从机器人当前实际腰部位置连续恢复 VR 遥操，
        避免重新接管时腰部目标发生突跳。

核心公式：

    offset = feedback - official_first
    corrected = official + offset

机器人端原始自定义目录：

    /home/nvidia/r1pro_vr_teleop/

Galaxea 官方目录：

    /home/nvidia/galaxea/

官方代码保持原样，没有因为该功能进行移动或直接修改。

目录说明：

    runtime/
        核心实现代码。

    sessions/
        实机 robot_startup.sh 使用的 selector session。

    orin_runtime_snapshot/
        当时 Orin 自定义 VR teleop 工作目录的完整源码快照。

    reference_success_versions/
        实机验证成功的关键历史版本。

    tools/
        rosbag 连续性验证工具。

    docs/
        实机使用方法和实现说明。

    provenance/
        来源、文件清单和哈希。

    scripts/
        本地封档完整性检查脚本。

详细实机操作：

    docs/REAL_ROBOT_USAGE.md

实现原理：

    docs/IMPLEMENTATION.md

本目录完成验证后作为历史功能封档。

后续 WBC、VR-to-Isaac、VLA 等工作不要继续在本目录中开发。

## 官方原版参考

目录：

    official_reference/

保存开发本功能时对应的 Galaxea 官方原版：

    vr_teleoperation_whole_body.launch.py
    R1PROVRTeleop_whole_body.d/

这些文件仅作为不可变基线和历史参考。

官方 Galaxea 文件没有因为本补偿功能被修改或移动。

详细说明：

    docs/OFFICIAL_REFERENCE.md
