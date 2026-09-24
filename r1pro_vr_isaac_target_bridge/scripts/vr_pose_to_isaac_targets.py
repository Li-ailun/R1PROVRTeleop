#!/usr/bin/env python3
"""Map Galaxea VrPose relative motion to three Isaac target prims over UDP."""

import json
import math
import os
import socket
import time
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Int32, String


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose(a):
    return [list(row) for row in zip(*a)]


def quat_matrix(q):
    x, y, z, w = q
    n = math.sqrt(x*x + y*y + z*z + w*w)
    x, y, z, w = x/n, y/n, z/n, w/n
    return [
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ]


def matrix_quat(m):
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        q = ((m[2][1]-m[1][2])/s, (m[0][2]-m[2][0])/s,
             (m[1][0]-m[0][1])/s, 0.25*s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0]-m[1][1]-m[2][2]) * 2
        q = (0.25*s, (m[0][1]+m[1][0])/s, (m[0][2]+m[2][0])/s,
             (m[2][1]-m[1][2])/s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1]-m[0][0]-m[2][2]) * 2
        q = ((m[0][1]+m[1][0])/s, 0.25*s, (m[1][2]+m[2][1])/s,
             (m[0][2]-m[2][0])/s)
    else:
        s = math.sqrt(1.0 + m[2][2]-m[0][0]-m[1][1]) * 2
        q = ((m[0][2]+m[2][0])/s, (m[1][2]+m[2][1])/s, 0.25*s,
             (m[1][0]-m[0][1])/s)
    n = math.sqrt(sum(v*v for v in q))
    return tuple(v/n for v in q)


# Orientation basis conversion remains a proper rotation. Translation uses
# the robot asset's observed forward convention separately (see map_vector).
C = [[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]


def map_vector(v):
    # Calibrated against the live Galaxea VrPose stream and FiveAges R1 USD.
    return (v[2], -v[0], v[1])


def parse_bool(value):
    normalized = str(value).strip().lower()
    if normalized == "true":
        return True
    if normalized == "false":
        return False
    raise ValueError(f"expected true or false, received {value!r}")


def body_target_position(
    anchor,
    mapped_delta,
    scale,
    gate_output,
    gate_enabled,
):
    horizontal = gate_output if gate_enabled else mapped_delta[:2]
    return (
        anchor[0] + scale * horizontal[0],
        anchor[1] + scale * horizontal[1],
        anchor[2] + scale * mapped_delta[2],
    )


# The current live run confirms that map_vector() already produces aligned
# horizontal axes: +X forward and +Y left.  Keep the gate projection explicit
# so a future mode-0 yaw calibration can replace it without changing the gate.
BODY_FORWARD_BASIS = (1.0, 0.0)
BODY_LEFT_BASIS = (0.0, 1.0)


class BodyHorizontalGate:
    """Project HMD motion into operator axes and emit one axis at a time."""

    NONE = "NONE"
    FORWARD_BACK = "FORWARD_BACK"
    LEFT_RIGHT = "LEFT_RIGHT"

    def __init__(
        self,
        window_sec,
        activation_threshold_m,
        enter_ratio,
        hold_ratio,
        release_threshold_m,
        lateral_enter_ratio=None,
    ):
        self.window_sec = float(window_sec)
        self.activation_threshold_m = float(activation_threshold_m)
        self.enter_ratio = float(enter_ratio)
        self.lateral_enter_ratio = float(
            enter_ratio if lateral_enter_ratio is None else lateral_enter_ratio)
        self.hold_ratio = float(hold_ratio)
        self.release_threshold_m = float(release_threshold_m)
        self.samples = deque()
        self.reset()

    def reset(self):
        self.samples.clear()
        self.state = self.NONE
        self.output_x = 0.0
        self.output_y = 0.0
        self.last_forward = 0.0
        self.last_left = 0.0
        self.window_forward = 0.0
        self.window_left = 0.0

    @staticmethod
    def _project(dx, dy):
        forward = dx * BODY_FORWARD_BASIS[0] + dy * BODY_FORWARD_BASIS[1]
        left = dx * BODY_LEFT_BASIS[0] + dy * BODY_LEFT_BASIS[1]
        return forward, left

    @staticmethod
    def _dominates(primary, secondary, threshold, ratio):
        return abs(primary) >= threshold and abs(primary) >= ratio * abs(secondary)

    def update(self, dx, dy, stamp):
        forward, left = self._project(float(dx), float(dy))
        self.last_forward = forward
        self.last_left = left
        stamp = float(stamp)
        self.samples.append((stamp, forward, left))
        cutoff = stamp - self.window_sec
        while self.samples and self.samples[0][0] < cutoff:
            self.samples.popleft()

        window_forward = sum(sample[1] for sample in self.samples)
        window_left = sum(sample[2] for sample in self.samples)
        self.window_forward = window_forward
        self.window_left = window_left
        enter_forward = self._dominates(
            window_forward, window_left,
            self.activation_threshold_m, self.enter_ratio,
        )
        enter_left = self._dominates(
            window_left, window_forward,
            self.activation_threshold_m, self.lateral_enter_ratio,
        )

        if self.state == self.FORWARD_BACK:
            if self._dominates(
                window_forward, window_left,
                self.release_threshold_m, self.hold_ratio,
            ):
                pass
            elif enter_left:
                self.state = self.LEFT_RIGHT
            else:
                self.state = self.NONE
        elif self.state == self.LEFT_RIGHT:
            if self._dominates(
                window_left, window_forward,
                self.release_threshold_m, self.hold_ratio,
            ):
                pass
            elif enter_forward:
                self.state = self.FORWARD_BACK
            else:
                self.state = self.NONE
        elif enter_forward:
            self.state = self.FORWARD_BACK
        elif enter_left:
            self.state = self.LEFT_RIGHT

        emitted_x = forward if self.state == self.FORWARD_BACK else 0.0
        emitted_y = left if self.state == self.LEFT_RIGHT else 0.0
        self.output_x += emitted_x
        self.output_y += emitted_y
        return emitted_x, emitted_y


def pose_tuple(msg):
    p, q = msg.pose.position, msg.pose.orientation
    return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)


class VrTargetBridge(Node):
    def __init__(self):
        super().__init__("r1pro_vr_isaac_target_bridge")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.destination = ("127.0.0.1", int(os.getenv("R1PRO_VR_TARGET_UDP_PORT", "49152")))
        self.frame_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.frame_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.frame_socket.bind(("127.0.0.1", int(os.getenv("R1PRO_VR_FRAME_UDP_PORT", "49156"))))
        self.frame_socket.setblocking(False)
        self.target_anchor = {name: None for name in ("left", "right", "body")}
        self.last_target = {name: None for name in ("left", "right", "body")}
        self.vr_anchor = None
        self.previous_body_position = None
        self.previous_control_mode = None
        self.scales = {
            "left": float(os.getenv("R1PRO_VR_LEFT_POSITION_SCALE", "1.0")),
            "right": float(os.getenv("R1PRO_VR_RIGHT_POSITION_SCALE", "1.0")),
            "body": float(os.getenv("R1PRO_VR_HEAD_POSITION_SCALE", "1.0")),
        }
        self.body_horizontal_gate = BodyHorizontalGate(
            window_sec=os.getenv("R1PRO_BODY_GATE_WINDOW_SEC", "0.30"),
            activation_threshold_m=os.getenv("R1PRO_BODY_GATE_ACTIVATION_M", "0.005"),
            enter_ratio=os.getenv("R1PRO_BODY_GATE_ENTER_RATIO", "1.8"),
            lateral_enter_ratio=os.getenv(
                "R1PRO_BODY_GATE_LATERAL_ENTER_RATIO", "0.8"),
            hold_ratio=os.getenv("R1PRO_BODY_GATE_HOLD_RATIO", "0.8"),
            release_threshold_m=os.getenv("R1PRO_BODY_GATE_RELEASE_M", "0.002"),
        )
        self.body_horizontal_gate_enabled = parse_bool(
            os.getenv("R1PRO_BODY_HORIZONTAL_GATE_ENABLED", "true")
        )
        self.analysis_mode_pub = self.create_publisher(
            Int32, "/r1pro/sim/vr_control_mode", 10)
        self.analysis_frame_pub = self.create_publisher(
            String, "/r1pro/sim/vr_frame_json", 10)
        self.analysis_gate_pub = self.create_publisher(
            String, "/r1pro/sim/body_gate_state", 10)
        self.create_subscription(PoseStamped, "/left_current_pose", lambda m: self.set_target("left", m), 10)
        self.create_subscription(PoseStamped, "/right_current_pose", lambda m: self.set_target("right", m), 10)
        self.create_subscription(PoseStamped, "/body_current_pose", lambda m: self.set_target("body", m), 10)
        self.create_timer(0.005, self.receive_vr)
        self.get_logger().info(
            "Ready: left/right controllers drive hand spheres; HMD drives "
            f"BodyTarget; horizontal_gate={self.body_horizontal_gate_enabled}"
        )

    def set_target(self, side, msg):
        pose = pose_tuple(msg)
        # During startup the controller briefly publishes an identity
        # placeholder before the first torso_link4 FK result is available.
        # It is not a physical body pose and must not become the HMD anchor.
        if side == "body" and math.sqrt(sum(value * value for value in pose[:3])) < 0.2:
            return
        if self.target_anchor[side] is None:
            self.target_anchor[side] = pose
            self.last_target[side] = self.target_anchor[side]
            self.get_logger().info(
                f"Captured {side} Isaac anchor at "
                f"[{pose[0]:.3f}, {pose[1]:.3f}, {pose[2]:.3f}]"
            )

    @staticmethod
    def vr_poses(frame):
        values = frame.get("poses", {})
        result = {}
        for side in ("left", "right", "body"):
            if side not in values or len(values[side]) != 2:
                return None
            p, q = values[side]
            if len(p) != 3 or len(q) != 4 or not all(math.isfinite(float(x)) for x in list(p)+list(q)):
                return None
            if math.sqrt(sum(float(x)*float(x) for x in q)) < 1.0e-6:
                return None
            result[side] = (tuple(float(x) for x in p), tuple(float(x) for x in q))
        return result

    def reanchor(self, vr):
        self.vr_anchor = vr
        self.target_anchor = dict(self.last_target)
        self.previous_body_position = vr["body"][0]
        self.body_horizontal_gate.reset()
        self.get_logger().info(
            "mode 0 VR zero pose anchored to current three Isaac targets; "
            "body horizontal single-axis gate reset"
        )

    def mapped_pose(self, side, current):
        p0, q0 = self.vr_anchor[side]
        p, q = current
        delta = map_vector(tuple(p[i] - p0[i] for i in range(3)))
        anchor = self.target_anchor[side]
        if side == "body":
            if self.body_horizontal_gate_enabled:
                previous = self.previous_body_position
                if previous is None:
                    previous = p
                step = map_vector(tuple(p[i] - previous[i] for i in range(3)))
                self.previous_body_position = p
                self.body_horizontal_gate.update(
                    step[0], step[1], time.monotonic()
                )
            position = body_target_position(
                anchor=anchor,
                mapped_delta=delta,
                scale=self.scales[side],
                gate_output=(
                    self.body_horizontal_gate.output_x,
                    self.body_horizontal_gate.output_y,
                ),
                gate_enabled=self.body_horizontal_gate_enabled,
            )
        else:
            position = tuple(anchor[i] + self.scales[side] * delta[i] for i in range(3))
        # Galaxea reports the inverse sense of the desired USD target-frame
        # delta: pitch-up must rotate the corresponding target axis upward.
        r_delta_vr = mat_mul(quat_matrix(q0), transpose(quat_matrix(q)))
        r_delta_robot = mat_mul(mat_mul(C, r_delta_vr), transpose(C))
        rotation = mat_mul(r_delta_robot, quat_matrix(anchor[3:]))
        return position + matrix_quat(rotation)

    def receive_vr(self):
        latest = None
        while True:
            try:
                payload, _ = self.frame_socket.recvfrom(8192)
            except BlockingIOError:
                break
            try:
                latest = json.loads(payload.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
        if latest is None:
            return
        vr = self.vr_poses(latest)
        if vr is None:
            return

        control_mode = int(latest.get("control_mode", -1))
        self.analysis_mode_pub.publish(Int32(data=control_mode))
        self.analysis_frame_pub.publish(String(
            data=json.dumps(latest, separators=(",", ":"))))
        if not all(self.target_anchor.values()):
            return
        previous_mode = self.previous_control_mode
        self.previous_control_mode = control_mode

        if control_mode != 0:
            self.analysis_gate_pub.publish(String(
                data=self.body_horizontal_gate.state))
            if previous_mode != control_mode:
                self.get_logger().info(
                    f"control_mode={control_mode}: targets frozen; VR motion is not accumulated"
                )
            return

        # Initial mode 0 entry and every nonzero -> 0 transition establish a
        # fresh clutch origin.  Return without publishing on this frame, so
        # all motion performed while paused is mathematically discarded.
        if previous_mode != 0 or self.vr_anchor is None:
            self.reanchor(vr)
            return

        for side in ("left", "right", "body"):
            if side == "left" and latest.get("left_disconnect", False):
                continue
            if side == "right" and latest.get("right_disconnect", False):
                continue
            pose = self.mapped_pose(side, vr[side])
            self.last_target[side] = pose
            packet = json.dumps({"kind": "vr_target", "side": side,
                                 "pose": pose}, separators=(",", ":"))
            self.sock.sendto(packet.encode("utf-8"), self.destination)
        self.analysis_gate_pub.publish(String(
            data=self.body_horizontal_gate.state))

    def destroy_node(self):
        self.frame_socket.close()
        self.sock.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = VrTargetBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
