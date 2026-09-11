# FiveAges 三舵轮控制逻辑审计

参考仓库：`https://github.com/fiveages-sim/robot_usds`

本实验使用旧目录中锁定在 commit `28b0cbec2f6411ac1904661dbc11654190db7118`
的本地快照，不跟随远程分支漂移。参考文件：

```text
vendor/robot_usds/humanoid/Galaxea_R1/steering_wheel_controller.py
vendor/robot_usds/mobile_base/steering_wheel_controller.usd
```

对位于 `(x_i, y_i)` 的第 `i` 个舵轮，上游逻辑计算：

```text
wheel_vx = vx - omega * y_i
wheel_vy = vy + omega * x_i
angle    = atan2(wheel_vy, wheel_vx)
speed    = hypot(wheel_vx, wheel_vy)
```

当转向角超出 `[-pi/2, pi/2]` 时，转向角加减 `pi`，同时反转轮毂速度，避免舵轮
进行不必要的 180 度转向。上游脚本还包含：

- 输入接近零时把转向角设为零并停止轮毂；
- 轮毂速度乘以经验比例 `50`；
- 输出 3 个 steering position 和 3 个 wheel velocity。

`50` 的物理含义不能仅凭脚本认定为 `1 / wheel_radius`；在进入闭环前必须通过 Isaac
位移实测标定，并确认 USD drive 的单位、符号和最大速度。

R1 Pro 组合场景中的 `ROS2SubscribeTwist` 没有覆盖 `topicName`，因此使用 Isaac Sim
5.1 节点定义的默认值 `cmd_vel`，在 ROS 图中的规范化名称为 `/cmd_vel`。

该逻辑天然支持 `vy`，所以 OCS2 侧使用类型 4 的全向模型更匹配；若使用类型 1，
OCS2 动力学只有前向速度和 yaw rate，会人为丢弃 R1 Pro 的横移能力。
