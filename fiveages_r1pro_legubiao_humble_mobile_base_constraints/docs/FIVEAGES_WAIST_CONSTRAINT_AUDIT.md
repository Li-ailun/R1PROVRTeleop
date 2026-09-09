# FiveAges R1 Pro 腰部控制审计与约束实验边界

## 结论

FiveAges 公开实现没有规定“R1 Pro 启动后必须弯腰”。R1 Pro 的默认
`home_1` 和 OCS2 `initialState.arm` 中四个 torso 关节均为零；控制器进入
HOME 状态时总是先选择 `home_configs_[0]`。`home_2` 是可切换的备用弯腰
构型，不是默认初始构型。

FiveAges 公开代码中有两条彼此独立的腰部机制：

1. `fixed_base.info` 中的 `bodyRelative` OCS2 软约束；
2. MOVEJ 状态中的 `WaistLiftingPlaner` 腰部轨迹规划。

第一条要求 `torso_link4` 接近直立和居中；第二条在收到显式腰部命令后，
将 `[x,z,phi]` 解算成前三个 torso 关节并生成平滑轨迹。公开实现没有把
双手末端目标自动转换成腰部目标。

## FiveAges 原始配置的实际语义

### 初始姿态

R1 Pro `ros2_controllers.yaml`：

```text
home_1 torso = [0, 0, 0, 0]
home_2 torso = [1.833, -2.792, -0.913, 0]
```

`StateHome::enter()` 明确把目标设为 `home_configs_[0]`。因此：

- 默认是零位、视觉上接近直立；
- FiveAges 提供弯曲的备用 HOME，但不会默认选它；
- `home_2` 不是 OCS2 的腰部约束。

### fixed_base OCS2 的 torso_link4 约束

R1 Pro `fixed_base.info` 原值：

```text
bodyRelative
{
  activate       true
  bodyLinkName   "torso_link4"
  rollTolerance  0.1
  pitchTolerance 0.1
  muRoll         5.0
  muPitch        5.0
  muPositionX    1.0
  muPositionY    1.0
}
```

`BodyRelativeConstraint` 的目标姿态是单位四元数，输出四个误差：

```text
[torso_link4 roll error,
 torso_link4 pitch error,
 torso_link4 relative/base x error,
 torso_link4 relative/base y error]
```

Z 不受该约束限制。因此它的目的不是让腰部弯曲，而是让腰部运动时尽量
保持 `torso_link4` 直立并位于底座上方。它只约束最终连杆姿态/位置，
没有直接规定 q1、q2、q3 各自应当如何分配。

### WaistLiftingPlaner

三关节模式使用的几何关系为：

```text
x   = l1*sin(q1) + l2*sin(q1+q2)
z   = l1*cos(q1) + l2*cos(q1+q2)
phi = q1 + q2 + q3
```

规划器还执行：

- 关节方向和零偏转换；
- 两支逆解及离当前姿态最近解选择；
- 关节限位过滤；
- 不可达目标裁剪；
- 限速、限加速度、限 jerk 的轨迹插值。

但它属于 `StateMoveJ`。腰部命令会进入/使用 MOVEJ 腰部控制链，按轨迹
直接生成关节目标；它不是 OCS2 双手跟踪中的状态代价，也不会依据双手
球体位置自动触发。

## 当前 constraints 目录与 FiveAges 的区别

当前 21D 控制器同时优化：

```text
base x/y/yaw + torso 4D + left arm 7D + right arm 7D
```

这是对 FiveAges `fixed_base`（18D 上身、底盘固定）的扩展。

当前新增的 `WaistReferenceCost` 也不是 FiveAges 原始 OCS2 项。当前链路是：

```text
手动 [x,z,phi]
  -> 原版 WaistLiftingPlaner 得到 q1_ref/q2_ref/q3_ref
  -> 持续的 OCS2 关节软参考
  -> 与双手、bodyRelative、输入代价和底盘一起联合优化
```

FiveAges 原始链路是：

```text
手动 [x,z,phi]
  -> StateMoveJ
  -> 原版 WaistLiftingPlaner 的完整轨迹
  -> 腰部关节命令
```

历史配置曾为了避免启动时重新塑形，将 `muPositionX/Y` 从 FiveAges 的
`1.0/1.0` 改为 `0.0/0.0`。严格 FiveAges 约束复刻于 2026-09-08 启用后，
它们已经恢复为 `1.0/1.0`；roll/pitch 也保持原值 `5.0/5.0`。

本实验目录的最终目标仍是 21D 协调控制，因此实验性的
`WaistReferenceCost` 和对应 ROS 输入入口保持启用。它与 FiveAges 原值
`bodyRelative` 同时生效：前者给 q1/q2/q3 协调构型，后者约束
`torso_link4` 的姿态和相对底盘位置，底盘、腰部和双臂仍由同一个 OCS2
求解。

稳定实测命令：

```text
[x,z,phi] = [0.10, 0.65, 0.00]
planner q approximately [0.405, -0.480, 0.075]
```

`phi=0` 意味着 q1+q2+q3 约为零，正是“前三关节弯曲，但 torso_link4
总体保持直立”的构型。这个结果不是偶然，而是命令和 FiveAges
`bodyRelative` 直立约束在语义上相互一致。

## 后续开发原则

冻结目录 `fiveages_r1pro_legubiao_humble_mobile_base` 不修改。所有约束实验
只在本目录进行。

后续必须把模式明确分开，不能称为同一个 FiveAges 腰部约束：

1. `fiveages_fixed_base_semantics`
   - 不启用自定义 `WaistReferenceCost`；
   - 使用 FiveAges 原值 `bodyRelative`；
   - 结果应是 torso_link4 接近直立，而不是自动弯腰。
2. `fiveages_movej_waist`
   - 显式腰部命令；
   - 完整使用 `WaistLiftingPlaner` 轨迹；
   - 不声称与双手 OCS2 同时求解。
3. `experimental_joint_ocs2_waist`
   - 保留当前已验证的 q1/q2/q3 软参考；
   - 与 21D OCS2 联合求解；
   - 明确标记为基于 FiveAges 规划器的扩展，而非上游原生行为。
4. `experimental_body_pose_ocs2_waist`
   - 后续若允许上半身前倾，应把可配置的 torso_link4 pitch 或
     `[x,z,phi]` 任务空间参考直接作为软目标；
   - 不能同时用固定 `phi=0` 和强 `muPitch`，再期望 torso_link4 明显前倾；
   - 第一轮只改变 torso 目标，不添加底盘优先靠近策略。

本 constraints 目录采用 `experimental_joint_ocs2_waist` 作为当前默认：
保留 21D 协调求解和三终端腰部参考，同时叠加 FiveAges `bodyRelative`
原始权重。它是“FiveAges 约束 + 21D 扩展”，不是上游原生 fixed-base
运行模式。

## 双末端目标确定性闸门（2026-09-09）

为避免 OCS2 先收到单臂目标并形成非对称 warm start，constraints 目录的
`isaac_target_ros_bridge.py` 实施以下契约：

1. 缓存左右当前末端姿态；
2. 同时满足“左右缓存齐备”和 `fsm_state=3` 后才开放目标；
3. 第一对左右目标使用同一个 ROS 时间戳并背靠背发布；
4. 以后任一球变化时，均重新发布缓存中的完整左右目标对；
5. 离开 FSM 3 后关闭闸门，重新进入时再次成对开放。

ROS 使用两个独立话题，因此这不是 DDS 传输层事务；其保证是应用层不会
主动制造“只有一侧目标存在”的状态。OCS2 在进入状态时本身已有左右当前
末端作为初始目标，随后接收同时间戳目标对。

隔离测试 `scripts/test_dual_sphere_bridge.sh` 覆盖 HOLD 阻断、FSM 3 成对
开放、同时间戳和单球变化刷新完整目标对。

## 审计来源

- FiveAges R1 Pro `config/ocs2/fixed_base.info`
- FiveAges R1 Pro `config/ros2_control/ros2_controllers.yaml`
- `arms_controller_common/src/FSM/StateHome.cpp`
- `arms_controller_common/src/FSM/StateMoveJ.cpp`
- `arms_controller_common/src/utils/WaistLiftingPlaner.cpp`
- 当前 `config/omni_mobile_humble.info`
- 当前 `WaistReferenceCost` 与 `CtrlComponent`
