# R1 Pro 腰部故障监听接口

每收到一帧腰部状态就检查全部 `errors[]`。**任一 `error_code != 0`，立即发布停止请求，直到监听进程重启。** 不等待第二帧，不依赖描述文本、VR 模式、OCS2、力矩或位置。监听器只发信号，由接入方执行自己的停机流程。

## 启动

工作站已编译过实机桥的 HDAS 消息时，可直接执行以下命令。监听器独立运行，无需启动实机桥或 OCS2。

```bash
cd /home/lixiang/PROJECT/R1PROVRTeleop/r1pro_torso_fault_monitor
./start.sh
```

也可以将整个 `r1pro_torso_fault_monitor` 目录拷给其他人。请保留目录名，使用 ROS 2 Humble 和系统 Python，并提前加载提供 `hdas_msg` 的原厂环境。若本仓库的工作站还没有编译消息，可在仓库根目录执行一次 `./r1pro_vr_real_robot_bridge/scripts/build_vendor_interfaces.sh`。各端需使用同一 ROS 域且能相互发现。

## ROS 2 接口

| 方向 | 话题 | 类型 | 用途 |
| --- | --- | --- | --- |
| 输入 | `/hdas/feedback_status_torso` | `hdas_msg/msg/FeedbackStatus` | 读取驱动上报的关节名称、错误码和描述 |
| 输出 | `/r1pro/torso_fault/stop` | `std_msgs/msg/Bool` | 收到 `true` 后，接入方锁定停止并执行清理 |
| 输出 | `/r1pro/torso_fault/status` | `std_msgs/msg/String` | JSON，含当前状态、原始时间戳、所有关节和首个故障帧的非零项 |

接收端只需标准消息。两个输出都采用 `RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)`。请用相同 QoS 接入，监听器仍在运行时，晚加入的程序也能收到保留的最新值。可在已加载 ROS 的终端分别查看。

```bash
ros2 topic echo /r1pro/torso_fault/stop std_msgs/msg/Bool --qos-reliability reliable --qos-durability transient_local
ros2 topic echo /r1pro/torso_fault/status std_msgs/msg/String --qos-reliability reliable --qos-durability transient_local --field data
```

### 接入已有程序

[example_stop.py](example_stop.py) 演示订阅布尔信号。可以单独运行 `python3 example_stop.py`，收到停止请求后它会打印原因并以退出码 `2` 退出。实际应用应在自己的停止路径中禁止新任务和指令、执行设备所需的安全停机，再退出程序。监听器不会杀进程、关闭 ROS 图或发机器人指令。

若已有 Python 程序直接订阅了原厂话题，也可从仓库根目录导入判断逻辑。每次运行只创建一个实例，保留到程序退出。

```python
from r1pro_torso_fault_monitor import TorsoFaultGuard

guard = TorsoFaultGuard()

def on_torso_status(msg):
    if guard.update(msg):
        stop_event.set()   # 接入方持有的 threading.Event，停止路径应可重复调用
```

## 如何解读

- `FAULT` 表示当前帧有非零错误码。例子包括 `w1 / 8192 / BOARD_OVER_TEMPERATURE`（板卡过温）和 `131072 / BLOCKAGE_PROTECTION`（堵转保护）。未知码、组合码、描述缺失、只收到部分关节也会按非零触发。
- `OK` 表示当前帧有且仅有 `w1…w4`，四项均为零。首次完整正常帧才输出 `false`。如果已经报过故障，即使当前又是 `OK`，`stop_requested` 和停止话题仍保持 `true`，`first_fault` 保留首次故障。先排查并清除故障，人工重启监听器和接入程序。
- `WAITING` 表示尚无数据，`INCOMPLETE` 表示零码帧缺少完整四关节信息，`STALE` 表示最近一次接收距今已达 3 秒（可用 `./start.sh --ros-args -p timeout_sec:=5.0` 调整）。这些情况单独报告，均不产生或解除硬件停止请求。断流时显示的关节值来自最后一帧。
- **不要把缓存的 `false` 当作运行许可。** 需要确认监控可用时，接入方还应检查状态消息是否持续到达、`state == "OK"` 且 `stop_requested == false`。监控进程退出、网络断开等情况由接入方自己的超时机制处理。
- 监听器按消息到达触发。上游约 1 Hz 时，驱动报告、网络和调度都会影响响应时间。输入使用与实机桥相同的传感器 QoS，丢失的帧无法补判。软件信号不能替代硬件急停。

## 离线验证

在仓库根目录执行。测试替换所有收发话题为随机测试名，只在本机独立域运行。

```bash
(
  export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97
  source /opt/ros/humble/setup.bash
  source r1pro_vr_real_robot_bridge/cache/vendor_interfaces/install/local_setup.bash
  python3 -B -m unittest discover -s r1pro_torso_fault_monitor/tests -v
)
```
