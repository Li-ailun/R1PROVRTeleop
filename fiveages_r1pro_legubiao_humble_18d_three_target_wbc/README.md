# R1 Pro 固定底盘 18D 三目标控制

该模块在工作站上生成实机桥需要的固定底盘配置。两个手柄控制左右末端，头盔控制 `torso_link4`。三个目标都在固定的 `base_link` 坐标系下表达。

| 项目 | 内容 |
| --- | --- |
| 状态 18D | 腰部 4 个、左臂 7 个、右臂 7 个关节的位置 |
| 输入 18D | 同一顺序的关节速度 |
| 跟踪参考 | 左末端、右末端、腰部各 3 个位置和 4 个四元数分量 |
| 执行 | POSITION 模式按策略采样上身关节位置，夹爪由实机桥独立处理 |
| 无底盘接口 | 不需要定位、里程计、底盘反馈或底盘速度命令 |

## 配置来源

- `../fiveages_r1pro_legubiao_humble_18d_dual_target_wbc` 提供 type 0 固定底盘模型定义、关节次序校验及 ROS 依赖。
- `../fiveages_r1pro_legubiao_humble_21d_three_target_wbc` 提供共享的控制器、机器人描述、三目标代价、腰部工作空间、肘部方向保持和关节约束。声明的控制频率为 100 Hz，MPC 为 40 Hz。
- `scripts/render_fixed_profile.py` 在启动时组合两套配置，关闭动态底盘保持。18D 模型中没有底盘变量。腰部和肘部约束在固定坐标系计算，第三个状态是腰部关节 3。重新进入 OCS2 时以最新实测关节重建三个初始目标、内部保持指令和肘部参考。

运行配置写入实机桥的 `cache/runtime/fixed_18d/`，动力学代码生成缓存单独位于 `cache/ocs2/galaxea_r1pro_fixed_18d/`。调整三目标或约束时继续编辑共享 WBC 的正式配置。

## 构建与验证

ROS 2 Humble 工作站需有原 18D 工作空间依赖、VR 消息和实机桥 HDAS 消息。首次部署或共享 C++ 源码发生变化后，从本目录编译共享包并离线检查模型。

```bash
../fiveages_r1pro_legubiao_humble_21d_three_target_wbc/scripts/build_overlay.sh
python3 -m pytest -q tests/test_profile.py
./tests/check_solver.sh
```

离线测试对比固定和移动底盘的运动学、腰部及肘部雅可比矩阵，运行三目标 MPC 并检查 18D 策略。

[实机桥的启动和本机闭环测试](../r1pro_vr_real_robot_bridge/README.md#fixed-base-18d)使用独立入口。18D 不提供底盘制动或停车功能，使用前应确认底盘已停稳且没有其他控制源。
