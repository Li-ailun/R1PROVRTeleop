"""Session-only left, right, and body 6D target gizmos for BODY_TRACKING."""

import json
import math
import os
from pathlib import Path
import socket
import time

import carb
import numpy as np
import omni.usd
from pxr import Gf, Usd, UsdGeom


TARGET_RX_PORT = int(os.environ.get("R1PRO_TARGET_ISAAC_UDP_PORT", "49152"))
TARGET_TX_PORT = int(os.environ.get("R1PRO_TARGET_ROS_UDP_PORT", "49153"))
POSITION_EPSILON_M = 0.0005
QUATERNION_EPSILON = 0.001
PUBLISH_PERIOD_S = 0.05
MAX_PACKETS_PER_FRAME = 32
BASE_LINK_PRIM_PATH = "/World/Galaxea_R1_Pro/base_link"


def load_body_workspace_bounds():
    """Read the active OCS2 bodyWorkspace bounds from its task file."""
    task_file = Path(os.environ.get("R1PRO_BODY_WORKSPACE_CONFIG", ""))
    if not task_file.is_file():
        return None

    section = None
    bounds = {"lowerBound": {}, "upperBound": {}}
    in_workspace = False
    depth = 0
    for raw_line in task_file.read_text(encoding="utf-8").splitlines():
        line = raw_line.split(";", 1)[0].strip()
        if not in_workspace:
            if line == "bodyWorkspace":
                in_workspace = True
            continue
        if line == "{":
            depth += 1
            continue
        if line == "}":
            depth -= 1
            if depth == 0:
                break
            section = None
            continue
        if line in bounds:
            section = line
            continue
        if section and line.startswith("("):
            fields = line.replace("(", " ").replace(")", " ").replace(",", " ").split()
            if len(fields) >= 3:
                bounds[section][int(fields[0])] = float(fields[2])

    if any(set(bounds[name]) != {0, 1, 2} for name in bounds):
        return None
    lower = tuple(bounds["lowerBound"][axis] for axis in range(3))
    upper = tuple(bounds["upperBound"][axis] for axis in range(3))
    return lower, upper


class EndEffectorTargetGizmos:
    """Expose three selectable world/odom 6D pose targets without saving the USD."""

    def __init__(self, stage):
        self.stage = stage
        self.current = {
            "left": (-0.034, 0.252, 0.638, 0.0, 0.707, 0.0, 0.707),
            "right": (-0.034, -0.252, 0.638, 0.0, 0.707, 0.0, 0.707),
            "body": (0.0, 0.0, 0.75, 0.0, 0.0, 0.0, 1.0),
        }
        self.targets = {}
        self.last_sent = {}
        self.synced = {side: False for side in self.current}
        self.last_publish_time = {side: 0.0 for side in self.current}
        self.last_wait_warning_time = {side: 0.0 for side in self.current}
        self.last_backlog_warning_time = 0.0
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind(("127.0.0.1", TARGET_RX_PORT))
        self.socket.setblocking(False)
        self.bridge_address = ("127.0.0.1", TARGET_TX_PORT)

        # All target prims live only in the anonymous session layer.  The
        # shared FiveAges USD remains byte-for-byte untouched on disk.
        # Keep the session layer as the live edit target so viewport gizmo
        # operations also remain ephemeral even if the source stage is shared.
        stage.SetEditTarget(stage.GetSessionLayer())
        UsdGeom.Xform.Define(stage, "/World/OCS2Targets")
        for side, pose in self.current.items():
            self._create_target(side, pose)
        self._create_body_workspace_visual()

        omni.usd.get_context().get_selection().set_selected_prim_paths(
            ["/World/OCS2Targets/LeftTarget"], True
        )
        carb.log_warn(
            "[R1PRO BODY_TRACKING] three 6D pose gizmos created; "
            "dark means waiting for measured poses"
        )

    def _create_body_workspace_visual(self):
        bounds = load_body_workspace_bounds()
        if bounds is None:
            carb.log_warn(
                "[R1PRO BODY WORKSPACE] visualization disabled: "
                "could not read R1PRO_BODY_WORKSPACE_CONFIG"
            )
            return

        lower, upper = bounds
        center = tuple((lo + hi) * 0.5 for lo, hi in zip(lower, upper))
        size = tuple(hi - lo for lo, hi in zip(lower, upper))
        root_path = f"{BASE_LINK_PRIM_PATH}/Link4Workspace"
        UsdGeom.Xform.Define(self.stage, root_path)

        thickness = 0.008
        edge_color = [Gf.Vec3f(1.0, 0.75, 0.05)]
        edge_index = 0
        for axis in range(3):
            other = [index for index in range(3) if index != axis]
            for first in (lower[other[0]], upper[other[0]]):
                for second in (lower[other[1]], upper[other[1]]):
                    position = list(center)
                    position[other[0]] = first
                    position[other[1]] = second
                    scale = [thickness, thickness, thickness]
                    scale[axis] = size[axis]
                    edge = UsdGeom.Cube.Define(
                        self.stage, f"{root_path}/Edge{edge_index:02d}"
                    )
                    edge.CreateSizeAttr(1.0)
                    edge.CreateDisplayColorAttr(edge_color)
                    edge.CreateDisplayOpacityAttr([0.85])
                    edge.AddTranslateOp().Set(Gf.Vec3d(*position))
                    edge.AddScaleOp().Set(Gf.Vec3d(*scale))
                    edge_index += 1

        carb.log_warn(
            "[R1PRO BODY WORKSPACE] base_link-local visualization created: "
            f"x=[{lower[0]:.3f},{upper[0]:.3f}] "
            f"y=[{lower[1]:.3f},{upper[1]:.3f}] "
            f"z=[{lower[2]:.3f},{upper[2]:.3f}]"
        )

    @staticmethod
    def _color(side, ready):
        if side == "left":
            return Gf.Vec3f(0.1, 0.8, 1.0) if ready else Gf.Vec3f(0.08, 0.24, 0.30)
        if side == "right":
            return Gf.Vec3f(1.0, 0.25, 0.15) if ready else Gf.Vec3f(0.30, 0.10, 0.07)
        return Gf.Vec3f(0.25, 1.0, 0.35) if ready else Gf.Vec3f(0.08, 0.30, 0.10)

    @staticmethod
    def _normalized_pose(pose):
        try:
            values = tuple(float(value) for value in pose)
        except (TypeError, ValueError):
            return None
        if len(values) != 7 or not all(math.isfinite(value) for value in values):
            return None
        norm = math.sqrt(sum(value * value for value in values[3:]))
        if norm < 1.0e-8:
            return None
        return values[:3] + tuple(value / norm for value in values[3:])

    def _create_orientation_axes(self, target_path):
        axis_length = 0.14
        tip_height = 0.035
        axes = (
            ("X", Gf.Vec3d(axis_length / 2.0, 0.0, 0.0), Gf.Vec3f(0.0, 90.0, 0.0),
             Gf.Vec3d(axis_length + tip_height / 2.0, 0.0, 0.0), Gf.Vec3f(1.0, 0.05, 0.05)),
            ("Y", Gf.Vec3d(0.0, axis_length / 2.0, 0.0), Gf.Vec3f(-90.0, 0.0, 0.0),
             Gf.Vec3d(0.0, axis_length + tip_height / 2.0, 0.0), Gf.Vec3f(0.05, 1.0, 0.05)),
            ("Z", Gf.Vec3d(0.0, 0.0, axis_length / 2.0), Gf.Vec3f(0.0, 0.0, 0.0),
             Gf.Vec3d(0.0, 0.0, axis_length + tip_height / 2.0), Gf.Vec3f(0.05, 0.25, 1.0)),
        )
        for name, shaft_position, rotation, tip_position, color in axes:
            axis_path = f"{target_path}/Axis{name}"
            UsdGeom.Xform.Define(self.stage, axis_path)

            shaft = UsdGeom.Cylinder.Define(self.stage, f"{axis_path}/Shaft")
            shaft.CreateAxisAttr(UsdGeom.Tokens.z)
            shaft.CreateRadiusAttr(0.006)
            shaft.CreateHeightAttr(axis_length)
            shaft.CreateDisplayColorAttr([color])
            shaft.AddTranslateOp().Set(shaft_position)
            shaft.AddRotateXYZOp().Set(rotation)

            tip = UsdGeom.Cone.Define(self.stage, f"{axis_path}/Tip")
            tip.CreateAxisAttr(UsdGeom.Tokens.z)
            tip.CreateRadiusAttr(0.016)
            tip.CreateHeightAttr(tip_height)
            tip.CreateDisplayColorAttr([color])
            tip.AddTranslateOp().Set(tip_position)
            tip.AddRotateXYZOp().Set(rotation)

    def _create_target(self, side, pose):
        target_path = f"/World/OCS2Targets/{side.capitalize()}Target"
        target = UsdGeom.Sphere.Define(self.stage, target_path)
        target.CreateRadiusAttr(0.045)
        translate_op = target.AddTranslateOp()
        translate_op.Set(Gf.Vec3d(*pose[:3]))
        orient_op = target.AddOrientOp()
        orient_op.Set(Gf.Quatf(pose[6], *pose[3:6]))
        color_attr = target.CreateDisplayColorAttr([self._color(side, ready=False)])
        target.CreateDisplayOpacityAttr([0.55])
        self._create_orientation_axes(target_path)
        self.targets[side] = (target, translate_op, orient_op, color_attr)
        self.last_sent[side] = self._read_pose(self.targets[side])

    @staticmethod
    def _read_pose(target_data):
        _, translate_op, orient_op, _ = target_data
        translation = translate_op.Get(Usd.TimeCode.Default())
        rotation = orient_op.Get(Usd.TimeCode.Default())
        imaginary = rotation.GetImaginary()
        return (
            float(translation[0]),
            float(translation[1]),
            float(translation[2]),
            float(imaginary[0]),
            float(imaginary[1]),
            float(imaginary[2]),
            float(rotation.GetReal()),
        )

    def _sync_from_current_pose(self, side, pose):
        if self.synced[side]:
            return
        pose = self._normalized_pose(pose)
        if pose is None:
            carb.log_warn(f"[R1PRO 21D TARGET] ignored invalid {side} current pose")
            return
        target, translate_op, orient_op, color_attr = self.targets[side]
        translate_op.Set(Gf.Vec3d(*pose[:3]))
        orient_op.Set(Gf.Quatf(pose[6], *pose[3:6]))
        color_attr.Set([self._color(side, ready=True)])
        target.CreateDisplayOpacityAttr().Set([0.82])
        self.current[side] = pose
        self.last_sent[side] = pose
        self.synced[side] = True
        carb.log_warn(
            f"[R1PRO 21D TARGET] {side} sphere READY at odom pose "
            f"({pose[0]:.4f}, {pose[1]:.4f}, {pose[2]:.4f})"
        )

    @staticmethod
    def _changed(first, second):
        position_delta = np.linalg.norm(np.asarray(first[:3]) - np.asarray(second[:3]))
        qa, qb = np.asarray(first[3:]), np.asarray(second[3:])
        quaternion_delta = min(np.linalg.norm(qa - qb), np.linalg.norm(qa + qb))
        return position_delta > POSITION_EPSILON_M or quaternion_delta > QUATERNION_EPSILON

    def _receive_current_poses(self):
        latest = {}
        processed = 0
        for _ in range(MAX_PACKETS_PER_FRAME):
            try:
                payload, _ = self.socket.recvfrom(4096)
            except BlockingIOError:
                break
            processed += 1
            try:
                message = json.loads(payload.decode("utf-8"))
                side = message.get("side")
                if message.get("kind") == "current" and side in self.current:
                    latest[side] = message.get("pose")
            except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError):
                carb.log_warn("[R1PRO 21D TARGET] ignored malformed current-pose packet")
        for side, pose in latest.items():
            self._sync_from_current_pose(side, pose)
        if processed == MAX_PACKETS_PER_FRAME:
            now = time.monotonic()
            if now - self.last_backlog_warning_time > 2.0:
                carb.log_warn("[R1PRO 21D TARGET] UDP backlog capped to protect Isaac UI")
                self.last_backlog_warning_time = now

    def update(self):
        self._receive_current_poses()
        now = time.monotonic()
        for side, target_data in tuple(self.targets.items()):
            pose = self._read_pose(target_data)
            if not self._changed(pose, self.last_sent[side]):
                continue
            if not self.synced[side]:
                if now - self.last_wait_warning_time[side] > 2.0:
                    carb.log_warn(
                        f"[R1PRO 21D TARGET] {side} sphere locked until current_pose arrives"
                    )
                    self.last_wait_warning_time[side] = now
                continue
            if now - self.last_publish_time[side] < PUBLISH_PERIOD_S:
                continue
            pose = self._normalized_pose(pose)
            if pose is None:
                carb.log_warn(f"[R1PRO 21D TARGET] rejected invalid {side} sphere pose")
                continue
            packet = json.dumps(
                {"kind": "target", "side": side, "pose": pose}, separators=(",", ":")
            ).encode("utf-8")
            self.socket.sendto(packet, self.bridge_address)
            self.last_sent[side] = pose
            self.last_publish_time[side] = now

    def close(self):
        self.socket.close()
