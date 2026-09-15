echo "============================================================"
echo "1. PREPARE NO-LIDAR LOCALIZATION"
echo "============================================================"

source /opt/ros/humble/setup.bash
source /home/nvidia/galaxea/install/setup.bash
source /home/nvidia/galaxea/sdk/setup.bash

export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/logger/Linux-aarch64/lib

SRC_CFG=/home/nvidia/galaxea/sdk/localization_app/share/localization_app/config/localization_setting.yml
TEST_CFG=/tmp/r1pro_rotation_no_lidar.yml
CALIB=/home/nvidia/galaxea/sdk/startup_config/share/startup_config/calib/robot_calibration.json

cp "$SRC_CFG" "$TEST_CFG"

sed -i -E \
's/^([[:space:]]*use_lidar:[[:space:]]*)true/\1false/' \
"$TEST_CFG"

echo "--- CONFIG ---"
grep -nE 'mode:|use_lidar:' "$TEST_CFG"

echo
echo "============================================================"
echo "2. MAKE SURE NO OLD LOCALIZATION IS RUNNING"
echo "============================================================"

pkill -INT -f "localization_app_node" 2>/dev/null || true
sleep 1

ps -ef | grep -E "[l]ocalization_app(_node)?" || true

echo
echo "============================================================"
echo "3. START LOCALIZATION_APP"
echo "============================================================"

rm -f /tmp/r1pro_rotation_localization.log

ros2 launch localization_app localization.py \
    config_file:="$TEST_CFG" \
    calibration_file:="$CALIB" \
    map_dir:=/tmp \
    output_dir:=/tmp \
    enable_log_file:=disable \
    > /tmp/r1pro_rotation_localization.log 2>&1 &

LOCALIZATION_PID=$!

echo "launch PID = $LOCALIZATION_PID"
echo "waiting for estimator..."
sleep 6

echo
echo "============================================================"
echo "4. VERIFY LOCALIZATION"
echo "============================================================"

ros2 node list | grep -E "localization" || true
ros2 topic info /localization/odom_results || true

echo
echo "============================================================"
echo "5. CHECK ONE ODOM MESSAGE"
echo "============================================================"

timeout 5s ros2 topic echo \
    /localization/odom_results \
    nav_msgs/msg/Odometry \
    --once

if [ $? -ne 0 ]; then
    echo
    echo "ERROR: localization 没有输出 odom"
    echo "========== LOG =========="
    tail -100 /tmp/r1pro_rotation_localization.log
else
    echo
    echo "============================================================"
    echo "6. START ROTATION TEST"
    echo "============================================================"
    echo
    echo "看到 ROTATION TEST START 后："
    echo "低速原地逆时针约 90°，然后立刻停住。"
    echo "不要前进，不要横移。"
    echo

    python3 /tmp/r1pro_rotation_test.py
fi

echo
echo "============================================================"
echo "TEST FINISHED"
echo "============================================================"
echo
echo "注意：localization_app 此时仍保持运行。"
echo "测试结果发给我后，我们再决定是否关闭。"










逆时针回来：
source /opt/ros/humble/setup.bash
source /home/nvidia/galaxea/install/setup.bash
source /home/nvidia/galaxea/sdk/setup.bash

echo "============================================================"
echo "CHECK CURRENT ODOM SESSION"
echo "============================================================"

ros2 topic info /localization/odom_results || {
    echo "ERROR: localization 已经停止。不要旋转机器人。"
    exit 1
}

cat >/tmp/r1pro_rotation_return_test.py <<'PY'
#!/usr/bin/env python3

import math
import time
import sys

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy


# 第一次逆时针旋转测试的原始起点
TARGET_X = 0.000020398
TARGET_Y = -0.000010174
TARGET_YAW = math.radians(-0.000332)

DURATION = 35.0


def yaw_from_q(q):
    return math.atan2(
        2.0 * (q.w*q.z + q.x*q.y),
        1.0 - 2.0*(q.y*q.y + q.z*q.z)
    )


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class ReturnMonitor(Node):
    def __init__(self):
        super().__init__("r1pro_rotation_return_monitor")

        qos = QoSProfile(depth=100)
        qos.reliability = QoSReliabilityPolicy.BEST_EFFORT
        qos.durability = QoSDurabilityPolicy.VOLATILE

        self.create_subscription(
            Odometry,
            "/localization/odom_results",
            self.cb,
            qos
        )

        self.first_time = None
        self.last_print = None

        self.x0 = None
        self.y0 = None
        self.yaw0 = None

        self.x = None
        self.y = None
        self.yaw = None

        self.max_dist_from_current_start = 0.0
        self.samples = 0

    def cb(self, msg):
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        yaw = yaw_from_q(msg.pose.pose.orientation)

        now = time.monotonic()

        if self.first_time is None:
            self.first_time = now
            self.last_print = now

            self.x0 = x
            self.y0 = y
            self.yaw0 = yaw

            print("")
            print("============================================================")
            print("RETURN ROTATION TEST START")
            print("============================================================")
            print(f"current x   = {x:+.9f} m")
            print(f"current y   = {y:+.9f} m")
            print(f"current yaw = {math.degrees(yaw):+.6f} deg")
            print("")
            print("目标：低速顺时针旋转，使 yaw 回到约 0 deg。")
            print("yaw 接近 0 后立刻停止并保持静止。")
            print("不要前进，不要横移。")
            print("")

            # 确认还是刚才同一个 odom session
            yaw_deg = math.degrees(yaw)
            if not (50.0 < yaw_deg < 120.0):
                print("ERROR:")
                print("当前 yaw 不在刚才约 +82.85 deg 的合理范围。")
                print("可能 localization 已重启或坐标系已改变。")
                print("不要移动机器人。")
                sys.exit(2)

        self.x = x
        self.y = y
        self.yaw = yaw
        self.samples += 1

        r = math.hypot(x - self.x0, y - self.y0)
        self.max_dist_from_current_start = max(
            self.max_dist_from_current_start,
            r
        )

        if now - self.last_print >= 1.0:
            err_xy = math.hypot(
                x - TARGET_X,
                y - TARGET_Y
            )

            err_yaw = wrap(yaw - TARGET_YAW)

            print(
                f"yaw={math.degrees(yaw):+8.3f} deg | "
                f"distance_to_original_xy={err_xy*1000:7.2f} mm | "
                f"yaw_error_to_original={math.degrees(err_yaw):+8.3f} deg"
            )

            self.last_print = now

    def done(self):
        return (
            self.first_time is not None
            and time.monotonic() - self.first_time >= DURATION
        )


rclpy.init()
node = ReturnMonitor()

wait_start = time.monotonic()

try:
    while rclpy.ok():

        rclpy.spin_once(node, timeout_sec=0.05)

        if node.first_time is None:
            if time.monotonic() - wait_start > 5.0:
                print("ERROR: 5 秒没有收到 odom")
                sys.exit(3)
            continue

        if node.done():
            break

    dx_from_rotation_start = node.x - node.x0
    dy_from_rotation_start = node.y - node.y0

    err_x = node.x - TARGET_X
    err_y = node.y - TARGET_Y
    err_pos = math.hypot(err_x, err_y)

    err_yaw = wrap(node.yaw - TARGET_YAW)

    print("")
    print("============================================================")
    print("RETURN ROTATION TEST RESULT")
    print("============================================================")

    print(f"samples                     : {node.samples}")

    print("")
    print("--- CLOCKWISE RETURN MOTION ---")
    print(f"delta_x                     : {dx_from_rotation_start:+.9f} m")
    print(f"delta_y                     : {dy_from_rotation_start:+.9f} m")
    print(
        f"delta_yaw                   : "
        f"{math.degrees(wrap(node.yaw-node.yaw0)):+.6f} deg"
    )

    print("")
    print("--- FINAL ABSOLUTE ODOM ---")
    print(f"x                           : {node.x:+.9f} m")
    print(f"y                           : {node.y:+.9f} m")
    print(f"yaw                         : {math.degrees(node.yaw):+.6f} deg")

    print("")
    print("--- ERROR TO ORIGINAL PRE-ROTATION POSE ---")
    print(f"x error                     : {err_x:+.9f} m")
    print(f"y error                     : {err_y:+.9f} m")
    print(f"position error              : {err_pos:.9f} m")
    print(f"position error              : {err_pos*1000:.3f} mm")
    print(f"yaw error                   : {math.degrees(err_yaw):+.6f} deg")

    print("")
    print("--- PATH ---")
    print(
        f"max displacement from return start : "
        f"{node.max_dist_from_current_start:.9f} m"
    )

    print("============================================================")

finally:
    node.destroy_node()
    rclpy.shutdown()
PY

chmod +x /tmp/r1pro_rotation_return_test.py

echo
echo "============================================================"
echo "START RETURN TEST"
echo "============================================================"
echo "看到 RETURN ROTATION TEST START 后："
echo "顺时针慢慢转回 yaw≈0°，然后保持不动。"
echo

python3 /tmp/r1pro_rotation_return_test.py




向前：
source /opt/ros/humble/setup.bash
source /home/nvidia/galaxea/install/setup.bash
source /home/nvidia/galaxea/sdk/setup.bash
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/logger/Linux-aarch64/lib

echo "============================================================"
echo "R1 PRO - 0.50 m FORWARD ODOM TEST"
echo "============================================================"

# ------------------------------------------------------------
# 1. 确保 localization_app 正在运行
# ------------------------------------------------------------

if ! ros2 topic info /localization/odom_results >/dev/null 2>&1; then

    echo "localization_app 未运行，启动 use_lidar=false..."

    SRC_CFG=/home/nvidia/galaxea/sdk/localization_app/share/localization_app/config/localization_setting.yml
    TEST_CFG=/tmp/r1pro_forward_no_lidar.yml
    CALIB=/home/nvidia/galaxea/sdk/startup_config/share/startup_config/calib/robot_calibration.json

    cp "$SRC_CFG" "$TEST_CFG"

    sed -i -E \
    's/^([[:space:]]*use_lidar:[[:space:]]*)true/\1false/' \
    "$TEST_CFG"

    ros2 launch localization_app localization.py \
        config_file:="$TEST_CFG" \
        calibration_file:="$CALIB" \
        map_dir:=/tmp \
        output_dir:=/tmp \
        enable_log_file:=disable \
        > /tmp/r1pro_forward_localization.log 2>&1 &

    echo "localization launch PID = $!"
    sleep 6
fi

echo
echo "============================================================"
echo "CHECK ODOM"
echo "============================================================"

ros2 topic info /localization/odom_results || {
    echo "ERROR: 没有 /localization/odom_results"
    exit 1
}

timeout 5s ros2 topic echo \
    /localization/odom_results \
    nav_msgs/msg/Odometry \
    --once \
    >/dev/null || {
        echo "ERROR: 5 秒内没有收到 odom"
        exit 2
    }

echo "ODOM OK"

# ------------------------------------------------------------
# 2. 创建测试程序
# ------------------------------------------------------------

cat >/tmp/r1pro_forward_050m_test.py <<'PY'
#!/usr/bin/env python3

import math
import time
import sys

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy,
)

TARGET_DISTANCE = 0.500       # 实际物理测量目标，m
BODY_TO_BASE_X = 0.0462       # 暂定 body -> base_link，m
DURATION = 35.0


def yaw_from_q(q):
    return math.atan2(
        2.0 * (q.w*q.z + q.x*q.y),
        1.0 - 2.0*(q.y*q.y + q.z*q.z),
    )


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def body_to_base(x, y, yaw):
    # body -> base_link 暂定为沿 body +x 方向 46.2 mm
    xb = x + BODY_TO_BASE_X * math.cos(yaw)
    yb = y + BODY_TO_BASE_X * math.sin(yaw)
    return xb, yb


def world_to_start_frame(dx, dy, yaw0):
    # world displacement -> 测试开始时机器人坐标系
    forward = math.cos(yaw0)*dx + math.sin(yaw0)*dy
    left = -math.sin(yaw0)*dx + math.cos(yaw0)*dy
    return forward, left


class ForwardMonitor(Node):

    def __init__(self):
        super().__init__("r1pro_forward_050m_monitor")

        qos = QoSProfile(depth=100)
        qos.reliability = QoSReliabilityPolicy.BEST_EFFORT
        qos.durability = QoSDurabilityPolicy.VOLATILE

        self.create_subscription(
            Odometry,
            "/localization/odom_results",
            self.cb,
            qos,
        )

        self.t0 = None
        self.last_print = None

        self.x0 = None
        self.y0 = None
        self.yaw0 = None

        self.xb0 = None
        self.yb0 = None

        self.x = None
        self.y = None
        self.yaw = None

        self.xb = None
        self.yb = None

        self.samples = 0

        self.max_abs_left = 0.0
        self.max_abs_yaw = 0.0

    def cb(self, msg):

        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        yaw = yaw_from_q(msg.pose.pose.orientation)

        xb, yb = body_to_base(x, y, yaw)

        now = time.monotonic()

        if self.t0 is None:

            self.t0 = now
            self.last_print = now

            self.x0 = x
            self.y0 = y
            self.yaw0 = yaw

            self.xb0 = xb
            self.yb0 = yb

            print("")
            print("============================================================")
            print("FORWARD TEST START")
            print("============================================================")

            print(f"body x0       = {x:+.9f} m")
            print(f"body y0       = {y:+.9f} m")
            print(f"yaw0          = {math.degrees(yaw):+.6f} deg")

            print("")
            print("现在低速直线向前移动实际 0.500 m。")
            print("到达地面 0.500 m 标记后立即停止。")
            print("尽量不要横移和旋转。")
            print("停止后保持不动，脚本会自动结束。")
            print("")

        self.x = x
        self.y = y
        self.yaw = yaw

        self.xb = xb
        self.yb = yb

        self.samples += 1

        # provisional base_link displacement
        dx = xb - self.xb0
        dy = yb - self.yb0

        forward, left = world_to_start_frame(
            dx,
            dy,
            self.yaw0
        )

        dyaw = wrap(yaw - self.yaw0)

        self.max_abs_left = max(
            self.max_abs_left,
            abs(left)
        )

        self.max_abs_yaw = max(
            self.max_abs_yaw,
            abs(dyaw)
        )

        if now - self.last_print >= 1.0:

            print(
                f"forward={forward:+.4f} m | "
                f"left={left:+.4f} m | "
                f"yaw={math.degrees(dyaw):+.3f} deg"
            )

            self.last_print = now

    def done(self):
        return (
            self.t0 is not None
            and time.monotonic() - self.t0 >= DURATION
        )


rclpy.init()
node = ForwardMonitor()

wait_start = time.monotonic()

try:

    while rclpy.ok():

        rclpy.spin_once(node, timeout_sec=0.05)

        if node.t0 is None:

            if time.monotonic() - wait_start > 5.0:
                print("ERROR: 5 秒内没有收到 odom")
                sys.exit(3)

            continue

        if node.done():
            break

    # --------------------------------------------------------
    # BODY 原始结果
    # --------------------------------------------------------

    raw_dx = node.x - node.x0
    raw_dy = node.y - node.y0

    raw_forward, raw_left = world_to_start_frame(
        raw_dx,
        raw_dy,
        node.yaw0,
    )

    # --------------------------------------------------------
    # provisional base_link 补偿结果
    # --------------------------------------------------------

    base_dx = node.xb - node.xb0
    base_dy = node.yb - node.yb0

    base_forward, base_left = world_to_start_frame(
        base_dx,
        base_dy,
        node.yaw0,
    )

    dyaw = wrap(node.yaw - node.yaw0)

    scale = base_forward / TARGET_DISTANCE
    error = base_forward - TARGET_DISTANCE

    print("")
    print("============================================================")
    print("FORWARD TEST RESULT")
    print("============================================================")

    print(f"samples                     : {node.samples}")

    print("")
    print("--- RAW odom->body ---")
    print(f"forward displacement        : {raw_forward:+.9f} m")
    print(f"left displacement           : {raw_left:+.9f} m")

    print("")
    print("--- provisional odom->base_link ---")
    print(f"forward displacement        : {base_forward:+.9f} m")
    print(f"left displacement           : {base_left:+.9f} m")
    print(
        f"yaw change                  : "
        f"{math.degrees(dyaw):+.6f} deg"
    )

    print("")
    print("--- COMPARED WITH PHYSICAL 0.500 m ---")
    print(f"physical reference          : {TARGET_DISTANCE:.6f} m")
    print(f"odom forward                : {base_forward:.6f} m")
    print(f"scale ratio                 : {scale:.6f}")
    print(f"scale error                 : {(scale-1.0)*100:+.3f} %")
    print(f"distance error              : {error:+.6f} m")
    print(f"distance error              : {error*1000:+.3f} mm")

    print("")
    print("--- STRAIGHTNESS ---")
    print(f"final lateral error         : {base_left:+.6f} m")
    print(f"final lateral error         : {base_left*1000:+.3f} mm")
    print(f"max |lateral|               : {node.max_abs_left*1000:.3f} mm")
    print(
        f"max |yaw deviation|         : "
        f"{math.degrees(node.max_abs_yaw):.6f} deg"
    )

    print("")
    if base_forward > 0:
        print("forward sign                : POSITIVE")
        print("如果实际是向机器人前方运动，则符合 OCS2 +x 约定。")
    else:
        print("forward sign                : NEGATIVE")
        print("如果实际是向机器人前方运动，则与 OCS2 +x 约定相反。")

    print("============================================================")

except KeyboardInterrupt:
    print("")
    print("TEST INTERRUPTED")

finally:

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
PY

chmod +x /tmp/r1pro_forward_050m_test.py

echo
echo "============================================================"
echo "START FORWARD TEST"
echo "============================================================"
echo
echo "看到 FORWARD TEST START 后："
echo "低速向机器人正前方实际移动 0.500 m。"
echo "到达标记后停止并保持静止。"
echo

python3 /tmp/r1pro_forward_050m_test.py



向左：
source /opt/ros/humble/setup.bash
source /home/nvidia/galaxea/install/setup.bash
source /home/nvidia/galaxea/sdk/setup.bash
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/logger/Linux-aarch64/lib

echo "============================================================"
echo "R1 PRO - 0.50 m LEFT ODOM TEST"
echo "============================================================"

if ! ros2 topic info /localization/odom_results >/dev/null 2>&1; then
    echo "ERROR: /localization/odom_results 当前没有运行。"
    echo "不要移动机器人，把这条结果发给我。"
    exit 1
fi

timeout 5s ros2 topic echo \
    /localization/odom_results \
    nav_msgs/msg/Odometry \
    --once >/dev/null || {
        echo "ERROR: 5 秒内没有收到 odom"
        exit 2
    }

echo "ODOM OK"

cat >/tmp/r1pro_left_050m_test.py <<'PY'
#!/usr/bin/env python3

import math
import time
import sys

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy,
)

TARGET = 0.500
BODY_TO_BASE_X = 0.0462
DURATION = 35.0


def yaw_from_q(q):
    return math.atan2(
        2.0 * (q.w*q.z + q.x*q.y),
        1.0 - 2.0*(q.y*q.y + q.z*q.z),
    )


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def body_to_base(x, y, yaw):
    xb = x + BODY_TO_BASE_X * math.cos(yaw)
    yb = y + BODY_TO_BASE_X * math.sin(yaw)
    return xb, yb


def world_to_start(dx, dy, yaw0):
    forward = math.cos(yaw0)*dx + math.sin(yaw0)*dy
    left = -math.sin(yaw0)*dx + math.cos(yaw0)*dy
    return forward, left


class Monitor(Node):

    def __init__(self):
        super().__init__("r1pro_left_050m_monitor")

        qos = QoSProfile(depth=100)
        qos.reliability = QoSReliabilityPolicy.BEST_EFFORT
        qos.durability = QoSDurabilityPolicy.VOLATILE

        self.create_subscription(
            Odometry,
            "/localization/odom_results",
            self.cb,
            qos,
        )

        self.t0 = None
        self.last_print = None

        self.x0 = None
        self.y0 = None
        self.yaw0 = None

        self.xb0 = None
        self.yb0 = None

        self.x = None
        self.y = None
        self.yaw = None

        self.xb = None
        self.yb = None

        self.samples = 0
        self.max_abs_forward = 0.0
        self.max_abs_yaw = 0.0

    def cb(self, msg):

        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        yaw = yaw_from_q(msg.pose.pose.orientation)

        xb, yb = body_to_base(x, y, yaw)

        now = time.monotonic()

        if self.t0 is None:

            self.t0 = now
            self.last_print = now

            self.x0 = x
            self.y0 = y
            self.yaw0 = yaw

            self.xb0 = xb
            self.yb0 = yb

            print("")
            print("============================================================")
            print("LEFT TEST START")
            print("============================================================")

            print(f"body x0 = {x:+.9f} m")
            print(f"body y0 = {y:+.9f} m")
            print(f"yaw0    = {math.degrees(yaw):+.6f} deg")

            print("")
            print("现在向机器人左侧低速横移实际 0.500 m。")
            print("不要前进/后退，尽量保持朝向。")
            print("到达标记后立即停住，不要再修位置。")
            print("")

        self.x = x
        self.y = y
        self.yaw = yaw
        self.xb = xb
        self.yb = yb

        self.samples += 1

        dx = xb - self.xb0
        dy = yb - self.yb0

        forward, left = world_to_start(dx, dy, self.yaw0)
        dyaw = wrap(yaw - self.yaw0)

        self.max_abs_forward = max(
            self.max_abs_forward,
            abs(forward)
        )

        self.max_abs_yaw = max(
            self.max_abs_yaw,
            abs(dyaw)
        )

        if now - self.last_print >= 1.0:

            print(
                f"left={left:+.4f} m | "
                f"forward={forward:+.4f} m | "
                f"yaw={math.degrees(dyaw):+.3f} deg"
            )

            self.last_print = now

    def done(self):
        return (
            self.t0 is not None
            and time.monotonic() - self.t0 >= DURATION
        )


rclpy.init()
node = Monitor()
wait_start = time.monotonic()

try:

    while rclpy.ok():

        rclpy.spin_once(node, timeout_sec=0.05)

        if node.t0 is None:

            if time.monotonic() - wait_start > 5.0:
                print("ERROR: 5 秒内没有收到 odom")
                sys.exit(3)

            continue

        if node.done():
            break

    # raw body
    raw_dx = node.x - node.x0
    raw_dy = node.y - node.y0

    raw_forward, raw_left = world_to_start(
        raw_dx,
        raw_dy,
        node.yaw0,
    )

    # provisional base_link
    dx = node.xb - node.xb0
    dy = node.yb - node.yb0

    forward, left = world_to_start(
        dx,
        dy,
        node.yaw0,
    )

    dyaw = wrap(node.yaw - node.yaw0)

    scale = left / TARGET
    error = left - TARGET

    print("")
    print("============================================================")
    print("LEFT TEST RESULT")
    print("============================================================")

    print(f"samples                     : {node.samples}")

    print("")
    print("--- RAW odom->body ---")
    print(f"left displacement           : {raw_left:+.9f} m")
    print(f"forward displacement        : {raw_forward:+.9f} m")

    print("")
    print("--- provisional odom->base_link ---")
    print(f"left displacement           : {left:+.9f} m")
    print(f"forward displacement        : {forward:+.9f} m")
    print(
        f"yaw change                  : "
        f"{math.degrees(dyaw):+.6f} deg"
    )

    print("")
    print("--- COMPARED WITH PHYSICAL 0.500 m ---")
    print(f"physical reference          : {TARGET:.6f} m")
    print(f"odom left                   : {left:.6f} m")
    print(f"scale ratio                 : {scale:.6f}")
    print(f"scale error                 : {(scale-1.0)*100:+.3f} %")
    print(f"distance error              : {error:+.6f} m")
    print(f"distance error              : {error*1000:+.3f} mm")

    print("")
    print("--- CROSS-COUPLING ---")
    print(f"final forward error         : {forward:+.6f} m")
    print(f"final forward error         : {forward*1000:+.3f} mm")
    print(
        f"max |forward|               : "
        f"{node.max_abs_forward*1000:.3f} mm"
    )
    print(
        f"max |yaw deviation|         : "
        f"{math.degrees(node.max_abs_yaw):.6f} deg"
    )

    print("")
    if left > 0:
        print("left sign                   : POSITIVE")
        print("若实际向机器人左侧移动，则符合 OCS2 +y 约定。")
    else:
        print("left sign                   : NEGATIVE")
        print("若实际向机器人左侧移动，则与 OCS2 +y 约定相反。")

    print("============================================================")

except KeyboardInterrupt:
    print("")
    print("TEST INTERRUPTED")

finally:

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
PY

chmod +x /tmp/r1pro_left_050m_test.py

echo
echo "============================================================"
echo "START LEFT TEST"
echo "============================================================"
echo
echo "看到 LEFT TEST START 后："
echo "向机器人左侧实际横移 0.500 m。"
echo "到达物理标记后立即停止，不再修位置。"
echo

python3 /tmp/r1pro_left_050m_test.py