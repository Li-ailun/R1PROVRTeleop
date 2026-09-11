# Galaxea 官方原版参考

本目录中的：

    official_reference/

保存 2026-08-30 Orin backup 中的 Galaxea 官方原版 VR teleoperation 参考文件。

包含：

    official_reference/
    ├── vr_teleoperation_whole_body.launch.py
    └── R1PROVRTeleop_whole_body.d/
        ├── hdas.yaml
        ├── mobiman.yaml
        ├── ros2_discover.yaml
        ├── system.yaml
        ├── teleop.yaml
        └── tools.yaml

这些文件用于记录开发补偿版本时所对应的官方基线。

重要原则：

    官方 Galaxea 文件没有因为补偿功能被修改或移动。

我们自己的实机功能位于：

    /home/nvidia/r1pro_vr_teleop/

并通过：

    sessions/R1PROVRTeleop_whole_body_selector.d/

接入官方 robot_startup.sh 启动框架。

因此封档中同时保存：

    official_reference/
        官方原版基线，只用于比较和追溯。

    runtime/
        我们整理出的补偿核心代码。

    sessions/
        我们实际使用的 selector session。

    orin_runtime_snapshot/
        /home/nvidia/r1pro_vr_teleop/ 的完整实机源码快照。

不要修改 official_reference/ 中的文件作为后续开发代码。
