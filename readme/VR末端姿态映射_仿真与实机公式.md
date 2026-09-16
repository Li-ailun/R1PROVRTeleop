# VR 末端姿态映射：Isaac 仿真与实机公式

## 1. 文档目的

本文记录 VR 头盔和左右手柄的相对位姿，如何分别映射成 Isaac 仿真与 R1 Pro 实机的三个 OCS2 目标：

```text
左手柄 → LeftTarget
右手柄 → RightTarget
VR 头盔 → BodyTarget
```

仿真与实机最终采用两套不同的姿态增量公式。两套公式都已经通过实际操作验证，不能为了代码形式统一而强行合并。

本文只描述 VR 目标位姿映射，不改变后续三目标 21D OCS2 的状态、输入、约束和代价定义。

---

## 2. 记号和坐标变换

对任意一个目标（left、right 或 body），定义：

```text
p0, R0       进入 mode0 时记录的 VR 锚点位姿
p,  R        当前 VR 位姿
pA, RA       进入 mode0 时对应的机器人目标锚点位姿
pT, RT       本帧生成的机器人目标位姿
```

其中：

- `R0`：VR 锚点四元数转换得到的旋转矩阵；
- `R`：当前 VR 四元数转换得到的旋转矩阵；
- `RA`：机器人当前末端或 `torso_link4` 的锚点旋转矩阵；
- 四元数在 ROS 中使用 `xyzw` 顺序；
- 所有旋转计算均先转换成正规旋转矩阵完成，最后再转换回单位四元数。

VR 旋转坐标系到机器人目标旋转坐标系的基变换为：

\[
C=
\begin{bmatrix}
0&0&-1\\
-1&0&0\\
0&1&0
\end{bmatrix}
\]

它是一个合法的旋转矩阵：

\[
C^TC=I,\qquad \det(C)=+1
\]

---

## 3. 仿真与实机共用的位置公式

首先计算 VR 相对位置增量：

\[
\Delta p_{vr}=p-p_0
\]

坐标分量映射为：

\[
M_p(\Delta x,\Delta y,\Delta z)
=
(\Delta z,-\Delta x,\Delta y)
\]

因此目标位置为：

\[
p_T=p_A+s\,M_p(p-p_0)
\]

其中 `s` 是对应目标的位置比例：

```text
left  → R1PRO_VR_LEFT_POSITION_SCALE
right → R1PRO_VR_RIGHT_POSITION_SCALE
body  → R1PRO_VR_HEAD_POSITION_SCALE
```

当前正常配置通常为 `1.0`。实机桥当前也按一倍增量发布。

位置映射与姿态映射是两件独立的事情。修正旋转方向时，不得连带修改已经验证正确的位置公式。

---

## 4. Isaac 仿真的姿态公式

### 4.1 VR 姿态增量

Isaac/FiveAges USD 目标经过实际校准后，使用下面的相对旋转：

\[
R_{\Delta vr}^{sim}=R_0R^T
\]

这里使用的是从当前姿态回到锚点姿态的旋转方向，而不是通常写法 `R0^T R`。这是根据 Galaxea `/vr_pose` 与 Isaac USD 目标坐标轴的实际表现确定的。

### 4.2 映射到机器人目标坐标系

\[
R_{\Delta robot}^{sim}
=C R_{\Delta vr}^{sim} C^T
\]

### 4.3 叠加到 Isaac 目标锚点

\[
R_T^{sim}
=R_{\Delta robot}^{sim}R_A
\]

所以完整仿真公式为：

\[
\boxed{
R_T^{sim}
=C(R_0R^T)C^T R_A
}
\]

该公式用于：

```text
r1pro_vr_isaac_target_bridge/
└── scripts/vr_pose_to_isaac_targets.py
```

对应代码的核心顺序为：

```python
r_delta_vr = R0 @ R.T
r_delta_robot = C @ r_delta_vr @ C.T
r_target = r_delta_robot @ R_anchor
```

这套公式已在 Isaac 中验证：手柄和头盔的上下、左右和旋转方向与目标球姿态一致。

---

## 5. 实机最终使用的姿态公式

实机不能直接复用上一节的仿真公式。实机最终采用“锚点局部增量 + 局部轴符号修正 + 变回 VR 世界坐标”的处理过程。

### 5.1 计算锚点局部旋转增量

\[
R_{local}=R_0^TR
\]

这个旋转表示当前手柄相对于 mode0 锚点，在锚点局部坐标系中的变化。

### 5.2 修正实机控制器轴方向

最终实机验证结果为：

```text
手柄局部 X 旋转：反向
手柄局部 Y 旋转：反向
手柄局部 Z 轴向旋转：保持正向
```

定义：

\[
S=
\begin{bmatrix}
-1&0&0\\
0&-1&0\\
0&0&1
\end{bmatrix}
\]

该矩阵表示绕局部 Z 轴旋转 180°，因此：

\[
S^TS=I,\qquad \det(S)=+1
\]

它不是镜像矩阵，不会产生非法的左手坐标系。

使用共轭变换修正局部旋转：

\[
R_{local}^{corrected}
=S R_{local} S
\]

由于 `S=S^T=S^{-1}`，该公式等价于合法的旋转基变换。对小角度轴向量的效果为：

\[
(\omega_x,\omega_y,\omega_z)
\longmapsto
(-\omega_x,-\omega_y,+\omega_z)
\]

### 5.3 将修正后的局部增量变回 VR 世界坐标

\[
R_{\Delta vr}^{real}
=R_0R_{local}^{corrected}R_0^T
\]

代入局部修正公式：

\[
R_{\Delta vr}^{real}
=R_0S(R_0^TR)SR_0^T
\]

### 5.4 映射并叠加到实机目标锚点

\[
R_{\Delta robot}^{real}
=C R_{\Delta vr}^{real}C^T
\]

\[
R_T^{real}
=R_{\Delta robot}^{real}R_A
\]

所以完整实机公式为：

\[
\boxed{
R_T^{real}
=C\left[R_0S(R_0^TR)SR_0^T\right]C^T R_A
}
\]

该公式用于：

```text
r1pro_vr_real_robot_bridge/
└── src/r1pro_real_bridge/vr_target_bridge.py
```

对应代码的核心顺序为：

```python
r_local = R0.T @ R
r_local_corrected = S @ r_local @ S
r_delta_vr = R0 @ r_local_corrected @ R0.T
r_delta_robot = C @ r_delta_vr @ C.T
r_target = r_delta_robot @ R_anchor
```

左右手使用完全相同的数学公式，不额外对左手或右手单独取反。

当前代码同样将该实机姿态公式用于 BodyTarget；因此修改该公式时必须同时检查左右手和头盔控制的躯干目标。

---

## 6. 当时旋转方向错误与修正过程

### 6.1 最初现象

最初将已在 Isaac 中正确的姿态公式直接用于实机目标后，实机表现为：

```text
手柄向右轴向旋转
→ 机器人末端向左旋转

手柄向左轴向旋转
→ 机器人末端向右旋转
```

左右机械臂都出现相同问题，因此根因不是左右手镜像关系，而是仿真目标坐标系与实机末端控制坐标约定不同。

### 6.2 第一次修正后的新问题

如果对整个姿态增量进行简单求逆或统一取反，轴向旋转可以暂时变正确，但原来正确的上下和左右摆动会一起反向：

```text
轴向旋转正确
但上下、左右全部反向
```

这证明实机需要的不是“所有旋转方向整体翻转”，而是有选择地处理手柄局部旋转轴。

### 6.3 最终修正

最终根据实机逐轴测试确定：

```text
local X → 反向
local Y → 反向
local Z → 正向
```

随后使用：

\[
S=\operatorname{diag}(-1,-1,+1)
\]

在手柄锚点局部坐标系中执行共轭变换，而不是对欧拉角分别做符号修改。

最终验证结果：

```text
左右手位置方向正确
左右手上下姿态正确
左右手左右姿态正确
左右手轴向旋转正确
```

因此形成当前正式规则：

```text
Isaac仿真 → 保留原姿态公式
R1 Pro实机 → 使用局部(-X,-Y,+Z)修正公式
```

---

## 7. 为什么不能用欧拉角直接取反

不应采用：

```text
roll  *= ±1
pitch *= ±1
yaw   *= ±1
```

原因包括：

1. 欧拉角依赖旋转顺序；
2. 大角度时存在耦合；
3. 接近奇异姿态时不连续；
4. 手柄局部轴会随锚点姿态改变；
5. 左右手或头盔初始姿态变化后，世界轴取反不再等价于局部轴修正。

当前公式始终使用旋转矩阵的乘法、转置和共轭变换，最后才转换回四元数，因此不会引入欧拉角奇异性。

---

## 8. mode0 相对增量与锚点规则

两套公式都必须配合相对增量锚定使用：

```text
进入 mode0
    ↓
记录当前 VR 位姿作为 p0、R0
    ↓
记录当前机器人实际末端/躯干位姿作为 pA、RA
    ↓
只计算 mode0 之后的新增位移和旋转
```

在 mode2 或其他非零模式中发生的手柄运动不得积累到下一次 mode0。

重新进入 mode0 时必须重新建立：

```text
VR锚点
机器人目标锚点
```

否则会在模式切换后出现目标跳变。姿态公式正确不能替代锚点重建逻辑。

---

## 9. 回归验证要求

以后只要修改以下任一内容：

- `C` 基变换；
- 仿真 `R0 @ R.T` 顺序；
- 实机局部旋转公式；
- `S` 符号矩阵；
- 左右手或头盔四元数顺序；
- 锚点叠加顺序；

都必须重新做逐轴验证。

### 9.1 仿真验证

在 Isaac 中分别验证：

```text
左手：上、下、左、右、左旋、右旋
右手：上、下、左、右、左旋、右旋
头盔：抬头、低头、左右倾斜、左右转头
```

确认目标球坐标轴方向与人体操作一致。

### 9.2 实机验证

先 dry-run 观察目标，再低速、小角度实机验证：

```text
左手局部 X 正/负旋转
左手局部 Y 正/负旋转
左手局部 Z 正/负旋转

右手局部 X 正/负旋转
右手局部 Y 正/负旋转
右手局部 Z 正/负旋转
```

不能只测试其中一只手，也不能只测试轴向旋转。

当前实机自动测试位于：

```text
r1pro_vr_real_robot_bridge/tests/test_vr_orientation.py
```

该测试锁定的最终约定为：

```text
local X tilt  → -1
local Y pitch → -1
local Z twist → +1
```

---

## 10. 维护结论

最终必须长期保留两套公式：

```text
Isaac：
RT = C (R0 R^T) C^T RA

实机：
RT = C [R0 S (R0^T R) S R0^T] C^T RA
S  = diag(-1,-1,+1)
```

两套公式服务于不同的目标坐标约定：

- 仿真公式对应 FiveAges Isaac USD 目标坐标系；
- 实机公式对应真实 R1 Pro 末端控制坐标系；
- 它们最终产生相同的人体操作直觉，但数学表达不应强制统一。

以后模型或设备发生变化时，应新增明确的设备/模型适配层，而不是直接覆盖已经验证成功的两套基准公式。
