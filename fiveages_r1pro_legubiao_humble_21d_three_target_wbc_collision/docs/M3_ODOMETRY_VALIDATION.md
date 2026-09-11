# M3：Isaac 底盘位姿与里程计验证

## 接口

新移动底盘运行时读取共享 USD 中由 PhysX 实际更新的 articulation 根刚体：

```text
/World/Galaxea_R1_Pro/base_link
```

`/World/Galaxea_R1_Pro` 仅是带 `ArticulationRootAPI` 的顶层容器，其变换在底盘
运动时保持不变，不能作为 odometry 位姿源。

Isaac Python 3.11 以最高 30 Hz 将世界位姿发送到 localhost UDP 49155。独立的
ROS Humble Python 3.10 桥发布：

```text
/r1pro/base_pose  geometry_msgs/PoseStamped
  frame_id: world
  含义: Isaac 世界坐标中的原始位姿

/r1pro/odom       nav_msgs/Odometry
  frame_id: odom
  child_frame_id: base_link
  含义: 相对于本次运行第一帧的位姿与滤波速度
```

`/r1pro/odom` 第一帧为零位姿。时间轴倒退或重置时，桥会重新建立 odometry 原点。

## 验收标准

- 静止时 `x/y/yaw` 基本稳定，速度回到接近零。
- `forward` 主要增加 `x`；`backward` 主要减小 `x`。
- `left` 主要增加 `y`；`right` 主要减小 `y`。
- `ccw` 主要增加 `yaw`；`cw` 主要减小 `yaw`。
- 平移时不应产生同量级的非目标轴漂移；原地旋转不应产生明显持续平移。
- 位姿、四元数、速度和时间戳不能出现 NaN/Inf。

上述符号基于标准 `base_link` 约定。如果实测相反，应先记录，再在底盘适配边界统一
修正，不能分别修改 OCS2、USD 和里程计三处。
