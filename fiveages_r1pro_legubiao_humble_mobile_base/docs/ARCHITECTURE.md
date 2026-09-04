# 21D 联合控制架构

## 数据流

```text
双末端目标 + 可选底盘目标
              |
              v
OCS2 OmniWheelBasedMobileManipulator
  state: x, y, yaw + 18 upper-body joints
  input: vx, vy, omega + 18 joint velocities
              |
       +------+-------------------+
       |                          |
       v                          v
上身预测状态 [3:21]          底盘输入 [0:3]
       |                          |
18 position commands       command watchdog
       |                          |
       |                  FiveAges swerve adapter
       |                          |
       |                  3 steering positions
       |                  3 wheel velocities
       +-------------+------------+
                     v
             Isaac R1 Pro articulation
                     |
          +----------+----------+
          |                     |
     18 joint states       base pose/odometry
          |                     |
          +----------+----------+
                     v
              OCS2 observation
```

## 为什么不把六个轮组关节直接加入优化状态

OCS2 需要的是机器人在地面的可观测位姿和可控速度，而末端任务也依赖
`base_x / base_y / base_yaw`。三个转向角和三个轮速只是执行器坐标，直接加入它们
不能替代底盘位姿；还会把滚动约束、转向翻转和里程计积分混入上层任务优化。

因此采用两层结构：OCS2 优化全向平面底盘，执行器适配层复用 FiveAges 的三舵轮
逆运动学。轮组关节仍由 Isaac 物理仿真，并用于底层诊断和里程计校验。

## 与当前 18D 控制器的差异

旧控制器默认 `state == joint positions`，这只对 fixed-base 的 18D 模型成立。移动模型
必须显式使用 `armDim` 和 base offset：

```text
observation.state.head(3)  <- Isaac base pose (x, y, yaw)
observation.state.tail(18) <- torso + dual-arm joint positions

upper-body command         <- future_state.tail(18)
base twist command         <- future_input.head(3)
```

所有相关修改都应位于本目录的 ROS overlay；旧目录不改。

## 实施顺序

1. 单独验证 FiveAges 三舵轮控制的方向和单位。
2. 建立 Isaac base pose/odometry 回传及时间戳约束。
3. 在 overlay 中改造状态/命令索引并增加 base twist 输出。
4. 增加限速、命令 watchdog、暂停归零和 FSM HOLD 归零。（已完成独立测试）
5. 在共享 Isaac USD 上通过 21D HOLD 门。
6. 先固定上身测试底盘小目标，再开启腰部，最后开启双末端目标。
