# 21D OCS2 双臂自然肘部方向软代价设计

状态：核心实现完成，等待 Isaac Sim 参数验收  
适用工程：`fiveages_r1pro_legubiao_humble_21d_three_target_wbc`  
首要验证环境：Isaac Sim 三目标 21D 闭环

## 1. 目标与边界

在现有 21D OCS2 中加入左右臂的自然肘部方向偏好，使满足同一末端 6D 位姿的多组近似等价构型中，优化器更倾向于“肘部向下并略向身体外侧”的类人姿态。

本功能是次级软代价，不改变以下架构：

```text
LeftTarget  ─┐
RightTarget ─┼─> 同一个 21D OCS2
BodyTarget  ─┘     base 3D + torso 4D + left arm 7D + right arm 7D
```

明确不做：

- 不新增独立双臂 14D IK；
- 不新增第四个笛卡尔目标；
- 不在 VR 桥或实机命令适配器中修改关节命令；
- 第一版不建立“手柄某轴运动硬绑定某个关节”的映射；
- 第一版不直接引入 SEW 角及其角度跨越处理；
- 仿真验收之前不在实机配置中启用。

## 2. 在现有系统中的位置

新增项和现有三个主要任务处于同一个最优控制问题中：

```text
J = J_left_ee
  + J_right_ee
  + J_body
  + J_elbow_left
  + J_elbow_right
  + J_posture
  + J_input
  + J_safety
```

其中 `J_elbow_*` 权重必须显著低于末端和 Body 跟踪任务。它只选择冗余构型，不能以明显增加末端误差为代价强迫肘部达到参考方向。

代码归属为：

```text
ros_ws/src/ocs2_mobile_manipulator/
```

`r1pro_vr_isaac_target_bridge` 和 `r1pro_vr_real_robot_bridge` 不包含该算法。

## 3. R1 Pro 肩、肘、腕代理点

当前规划 URDF 的单臂结构是：

```text
joint1: Y
joint2: X
joint3: Z
joint4: Y   <- 主要肘屈伸
joint5: Z
joint6: Y   <- 腕部中心起点
joint7: X
```

URDF 中 link 原点位于对应 child joint 的关节原点。因此第一版采用：

| 代理点 | 左臂 frame | 右臂 frame | 理由 |
|---|---|---|---|
| S：肩部/上臂起点 | `left_link3` | `right_link3` | joint3 中心，上臂实体段从这里通向 joint4 |
| E：肘中心 | `left_link4` | `right_link4` | joint4 中心，即主要肘屈伸轴 |
| W：腕中心 | `left_link6` | `right_link6` | joint6 中心，位于主要前臂末端且排除 joint6/7 手腕动作 |

不使用 `left_gripper_center/right_gripper_center` 作为 W。末端中心位于 joint6/7 之后，使用它会让腕部姿态变化反向改变肘部方向代价，增加与末端姿态任务冲突的风险。

实现前必须用 FK 可视化再次确认三个点落在预期关节中心。若模型版本改变，启动时必须校验全部 frame 存在，不能静默回退到其他 frame。

## 4. 肘部方向几何

对每条手臂，令世界坐标下：

```text
pS = shoulder frame position
pE = elbow frame position
pW = wrist frame position
u  = pW - pS
v  = pE - pS
```

肘点在肩腕轴之外的偏移为：

\[
\alpha = \frac{v^T u}{u^T u + \epsilon_a^2}
\]

\[
r = v - \alpha u
\]

采用平滑归一化：

\[
d = \frac{r}{\sqrt{r^T r + \epsilon_d^2}}
\]

`d` 表示肘部绕肩腕轴的偏转方向。这里不使用 `clamp`、硬阈值或条件分支参与状态求导。

### 4.1 近伸直姿态退化

手臂接近伸直时，`r` 接近零，肘部方向没有可靠定义。使用连续门函数：

\[
\beta = \frac{r^T r}{r^T r + \epsilon_g^2}
\]

当弯曲充分时 `beta -> 1`；接近伸直时 `beta -> 0`。软代价自然减弱，不允许用 `if (norm < epsilon)` 突然开关。

## 5. 自然参考方向

第一版参考方向以移动底盘的 yaw 和世界重力方向构造：

```text
base local X = 前
base local Y = 左
world Z      = 上
```

底盘局部自然方向为：

\[
d_{L,nat}^{base}=normalize([0,+w_{out},-w_{down}])
\]

\[
d_{R,nat}^{base}=normalize([0,-w_{out},-w_{down}])
\]

世界参考为：

\[
d_{ref}^{world}=R_z(yaw_{base})d_{ref}^{base}
\]

这样左右方向严格镜像，底盘平移不影响代价，底盘转向后“身体外侧”会随机器人一起转动，而“向下”仍与重力一致。

第一版不直接使用 torso 四元数定义参考方向。这样可以避免 BodyTarget 的俯仰动作把“向下”旋转为非重力方向。若后续实测需要让肘部随躯干 roll/pitch，可在第二版增加可选的 torso-relative 模式。

`w_down`、`w_out` 只定义方向比例，不是 OCS2 代价权重。建议初始实验以 `w_down=1.0`、`w_out=0.25~0.40` 扫描，最终值必须由仿真动作回归确定。

## 6. OCS2 残差形式

每条手臂使用三维残差：

\[
h = \beta(d-d_{ref})
\]

通过三个 `QuadraticPenalty(mu)` 加入 `StateSoftConstraint`：

\[
J_{elbow}=\frac{1}{2}\mu\|h\|^2
\]

在正常弯曲且 `d`、`d_ref` 接近单位向量时：

\[
\frac{1}{2}\|d-d_{ref}\|^2 = 1-d^Td_{ref}
\]

因此它与目标设计中的点积代价等价；在接近伸直时，`beta` 使它平滑退化。

左右臂分别配置 `muLeft` 和 `muRight`，第一轮应保持相等。禁止使用负权重，`epsilon` 必须严格为正。

## 7. 一阶导数

该工程当前启用 `usePreComputation=true`，现有 Body 约束通过 Pinocchio 位置及位置 Jacobian提供解析线性化。肘部代价应沿用相同路径，不应为了这一项切换整个工程到另一套 CppAD kinematics。

设：

```text
Ju = JW - JS
Jv = JE - JS
D  = u^T u + epsilon_a^2
N  = v^T u
```

则：

\[
J_D=2u^TJ_u
\]

\[
J_N=u^TJ_v+v^TJ_u
\]

\[
J_\alpha=\frac{D J_N-N J_D}{D^2}
\]

\[
J_r=J_v-uJ_\alpha-\alpha J_u
\]

令 `rho=sqrt(r^T r + epsilon_d^2)`：

\[
J_d=\left(\frac{I}{\rho}-\frac{rr^T}{\rho^3}\right)J_r
\]

\[
J_\beta=\frac{2\epsilon_g^2}{(r^Tr+\epsilon_g^2)^2}r^TJ_r
\]

最终：

\[
J_h=\beta(J_d-J_{ref})+(d-d_{ref})J_\beta
\]

`J_ref` 只在 base yaw 列非零，可由 `Rz(yaw)` 的解析导数得到。实现后必须用中心差分对随机有效状态逐列检查解析 Jacobian。

## 8. mode 0 / FSM=3 连续接管

不能在进入 OCS2 的第一帧突然施加完整自然参考。现有 `CtrlComponent::resetMpc()` 已在每个新 OCS2 session 中：

- 从实际 HOLD 姿态初始化 21D observation；
- 捕获当前姿态正则参考；
- 将三个笛卡尔目标锚定到当前机器人姿态；
- 在 MPC worker 启动前完成上述更新。

肘部参考应复用这个时机：

```text
resetMpc()
  -> interface_->captureElbowDirectionReference(observation_.state,
                                                  observation_.time)
```

捕获内容为左右当前 `d` 转换到 base-yaw 局部坐标后的 `d_entry_base`。随后在 `transitionDuration` 内平滑过渡：

\[
\tau=clip((t-t_0)/T,0,1)
\]

\[
\gamma=3\tau^2-2\tau^3
\]

\[
d_{ref}^{base}(t)=normalize((1-\gamma)d_{entry}^{base}+\gamma d_{nat}^{base})
\]

时间上的 `clip` 不依赖优化状态，不影响状态 Jacobian的连续性。`T` 必须可配置，初始建议为 2 秒。

若进入 session 时 `beta` 很小，当前肘部方向无效，则记录该侧 entry reference 无效并直接使用自然参考；由于残差仍乘以 `beta`，接近伸直时不会突然施加强力方向代价。

实机桥已经在 mode 0 重新进入时创建新的 FSM=3/OCS2 session，因此不需要增加新的 VR 消息或实机桥状态机。

## 9. 文件级实施方案

### 9.1 `ocs2_mobile_manipulator`

新增：

```text
include/ocs2_mobile_manipulator/constraint/ElbowDirectionConstraint.h
src/constraint/ElbowDirectionConstraint.cpp
```

职责：

- 持有 S/E/W frame 配置；
- 使用 `PinocchioEndEffectorKinematics` 获取六个 frame 的位置和 Jacobian；
- 计算左右 `h` 和 `Jh`；
- 通过类似现有 `WaistReference` 的共享快照保存 session entry reference、捕获时间和有效标志，确保 OCS2 clone 读取同一个不可撕裂的参考；
- 输出六维 constraint residual；
- 对近奇异状态保持有限值和有限 Jacobian。

修改：

```text
include/ocs2_mobile_manipulator/MobileManipulatorInterface.h
src/MobileManipulatorInterface.cpp
CMakeLists.txt
```

增加：

```text
getElbowDirectionConstraint(...)
captureElbowDirectionReference(state, time)
clearElbowDirectionReference()
```

`captureElbowDirectionReference()` 使用 `MobileManipulatorInterface` 自己持有的 Pinocchio model/data 副本执行一次 FK。该调用只发生在 MPC worker 停止的 `resetMpc()` 阶段，不能与 MPC pre-computation 共享并发写入中的 Pinocchio data，也不能从 soft-constraint clone 反向取内部对象。

在 `bodyTracking` 与 `bodyWorkspace` 附近注册：

```text
problem_.stateSoftConstraintPtr->add("elbowDirection", ...)
```

### 9.2 `ocs2_arm_controller`

修改：

```text
src/control/CtrlComponent.cpp
```

只在 `resetMpc()` 中加入 session reference 捕获，并在非实时可视化路径发布诊断。不要在 100 Hz 命令输出路径重新计算或动态修改参考。

实机使用独立的 `ocs2_arm_controller` overlay，因此仿真验收后必须把同一处 `resetMpc()` 变更同步到：

```text
r1pro_vr_real_robot_bridge/ocs2_real_overlay/src/ocs2_arm_controller/
```

`ocs2_mobile_manipulator` 本体仍由 21D WBC workspace 提供，不应在实机桥内复制第二份。

### 9.3 配置

在 `config/omni_mobile_humble.info` 增加实验配置：

```text
elbowDirection
{
  activate           true

  leftShoulderFrame  "left_link3"
  leftElbowFrame     "left_link4"
  leftWristFrame     "left_link6"

  rightShoulderFrame "right_link3"
  rightElbowFrame    "right_link4"
  rightWristFrame    "right_link6"

  muLeft             0.0005
  muRight            0.0005
  downWeight         1.0
  outwardWeight      0.30
  axisEpsilon        1e-4
  directionEpsilon   1e-3
  gateEpsilon        0.03
  transitionDuration 2.0
}
```

数值仅为安全占位和首轮扫描起点，不是最终参数。`activate=false` 或 `mu=0` 时必须不改变现有优化问题的行为。

当前首轮仿真配置使用 `muLeft=muRight=0.0005`。左右臂复位姿态与实机保持一致：

```text
joint1 =  0.25 rad
joint4 = -2.018 rad
其余关节 = 0
```

该姿态同时写入 `initialState.arm`、`robot.mobile.yaml/home_1` 和闭环测试的 RESET 数组，避免 HOME、MPC 初始化与测试基准不一致。

新增独立仿真入口：

```text
scripts/start_ocs2_elbow_experiment.sh
```

该入口只在生成的 `cache/runtime/omni_mobile_humble.info` 中启用实验项，不直接改写正式源配置。实机 `start_ocs2.sh` 在仿真验收前继续得到 `activate=false`。

## 10. 诊断数据

以已有非实时可视化更新频率发布：

```text
/r1pro/elbow_direction_metrics
```

至少包含：

```text
left_dot             dL dot dL_ref
right_dot            dR dot dR_ref
left_gate            betaL
right_gate           betaR
left_bend_distance   norm(rL)
right_bend_distance  norm(rR)
left_cost
right_cost
reference_blend      gamma
```

诊断不得在 MPC cost 的实时调用中打印日志。启动时只打印一次实际 frame、权重、epsilon 和过渡时间。

## 11. 测试设计

### 11.1 单元测试

新增：

```text
test/testElbowDirectionConstraint.cpp
```

覆盖：

1. 配置 frame 缺失时启动失败；
2. 左右镜像参考正确；
3. 整机 X/Y 平移不改变残差；
4. 底盘 yaw 与参考共同旋转时残差不变；
5. 接近伸直时无 NaN/Inf，残差和梯度平滑减弱；
6. 正常弯曲时 `beta` 接近 1；
7. 解析 Jacobian 与中心差分一致；
8. `activate=false` 时不向 OCP 注册该项；
9. session 捕获瞬间左右残差接近零；
10. transition 完成后参考达到左右自然镜像方向。

### 11.2 仿真回归

先保持三个目标固定，进入 OCS2 后观察 5 秒，确认：

- 无接管跳变；
- 无底盘自发持续运动；
- 无腕部或 joint7 突然内陷；
- 三个目标误差没有阶跃恶化。

随后完成：

1. 双手共同向前伸；
2. 双手向两侧展开；
3. 左、右单手分别横向扇形运动；
4. 单手上下运动并改变末端姿态；
5. 末端位置固定、只改变姿态；
6. 接近伸直但不触及关节限位；
7. BodyTarget 平移、俯仰和 yaw 变化；
8. mode 2 -> mode 0 重入三次。

每组动作对比 `activate=false/true`，记录：

- 左右末端位置和姿态误差；
- BodyTarget 误差；
- `dot(d,d_ref)` 与 `beta`；
- 21 个状态和输入峰值；
- joint3 至 joint7 的运动分配；
- MPC 求解时间、超时和数值稳定日志；
- 底盘无目标摆动量。

## 12. 仿真验收门

必须同时满足：

- 三目标功能与 21D 联合求解保持正常；
- 左右肘部趋势镜像正确；
- 正常弯曲区间的方向指标明显改善；
- 末端和 Body 误差没有持续性明显恶化；
- 无新增关节限位、workspace 或安全约束违规；
- mode 重入没有关节目标阶跃；
- 近伸直状态无 NaN、求解发散或方向翻转；
- MPC 计算时间增量可接受；
- 关闭功能后能够恢复原基准行为。

通过前不得同步启用实机配置。

## 13. 实机迁移门

仿真通过后按以下顺序：

```text
同步 ocs2_arm_controller resetMpc 变更到实机 overlay
-> 重建 21D WBC workspace
-> 重建实机 ocs2_arm_controller overlay
-> 保持 R1PRO_REAL_MOTION_ENABLED=false 做 dry-run
-> 检查预测关节步长、目标误差和肘部指标
-> 小权重、低速、小范围实机动作
-> 逐步扩大动作范围
```

实机阶段继续保留现有 8 度关节步长锁定、状态/命令超时、FSM 独占、reset 和 mode 0 目标握手。肘部代价不能绕过任何现有安全门。

## 14. 第二阶段候选

第一版验证后才能评估：

- torso-relative 参考方向；
- 人体肘部 Tracker 驱动的动态参考；
- SEW 角代价；
- joint5/6/7 的极低权重腕部中心姿态偏好；
- 简化自碰撞与肘部躯干安全距离。

这些项目不应与第一版同时上线，否则无法判断动作改善来自哪一个代价，也会显著增加实机调参风险。
