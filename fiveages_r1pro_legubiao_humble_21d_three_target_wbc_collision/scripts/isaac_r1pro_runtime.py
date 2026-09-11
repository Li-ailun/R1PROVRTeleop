#!/usr/bin/env python3
"""Open the unmodified FiveAges R1 Pro environment and run its embedded ROS graph."""

from isaacsim import SimulationApp

# Register ROS OmniGraph node types during Kit startup. Enabling the extension
# immediately before composing a graph-heavy USD races the graph registry in 5.1.
simulation_app = SimulationApp(
    {"headless": False, "extra_args": ["--enable", "isaacsim.ros2.bridge"]}
)

import json
import math
from pathlib import Path
import socket
import time

import carb
import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom


PROJECT_ROOT = Path(__file__).resolve().parent.parent
STAGE = str(
    PROJECT_ROOT
    / "vendor/robot_usds/humanoid/Galaxea_R1/env_r1pro/empty.usd"
)

TARGET_PORT = 49152
BRIDGE_PORT = 49153
TARGET_POSITION_EPSILON_M = 0.0005
TARGET_QUATERNION_EPSILON = 0.001
TARGET_PUBLISH_PERIOD_S = 0.05
MAX_UDP_PACKETS_PER_FRAME = 32

context = omni.usd.get_context()
if not context.open_stage(STAGE):
    raise RuntimeError(f"Failed to open FiveAges stage: {STAGE}")

# open_stage() is asynchronous in Isaac Sim 5.1. Accessing or playing an
# incompletely composed OmniGraph can crash Kit, so wait for composition.
deadline = time.monotonic() + 120.0
while context.get_stage_loading_status()[2] > 0:
    simulation_app.update()
    if time.monotonic() > deadline:
        raise TimeoutError(f"Timed out loading FiveAges stage: {STAGE}")

# Allow graph node types and physics handles to initialize after composition.
for _ in range(10):
    simulation_app.update()

stage = context.get_stage()
required = (
    "/World/Galaxea_R1_Pro",
    "/World/Galaxea_R1_Pro/Graph/ROS_JointStates",
)
missing = [path for path in required if not stage.GetPrimAtPath(path).IsValid()]
if missing:
    raise RuntimeError(f"FiveAges stage is incomplete; missing prims: {missing}")


class EndEffectorTargetGizmos:
    """Isaac transform gizmos isolated from ROS through localhost UDP."""

    def __init__(self, usd_stage):
        self.stage = usd_stage
        # Create all USD prims before timeline.play().  Authoring new prims from
        # the runtime loop races the stage's embedded ROS OmniGraph in Kit 5.1.
        self.current = {
            "left": (-0.011, 0.254, 0.625, -0.002, 0.685, 0.002, 0.729),
            "right": (-0.010, -0.172, 0.630, 0.038, 0.684, 0.036, 0.727),
        }
        self.targets = {}
        self.last_sent = {}
        self.synced = {"left": False, "right": False}
        self.last_publish_time = {"left": 0.0, "right": 0.0}
        self.last_wait_warning_time = {"left": 0.0, "right": 0.0}
        self.last_backlog_warning_time = 0.0
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind(("127.0.0.1", TARGET_PORT))
        self.socket.setblocking(False)
        self.bridge_address = ("127.0.0.1", BRIDGE_PORT)
        # Keep all interactive targets in the session layer.  Viewport W/E
        # edits therefore remain temporary and never modify the FiveAges USD.
        self.stage.SetEditTarget(self.stage.GetSessionLayer())
        UsdGeom.Xform.Define(self.stage, "/World/OCS2Targets")
        for side, pose in self.current.items():
            self._create_target(side, pose)

        # Select the left target so that the first interaction is discoverable.
        # Selection changes GUI state only; it does not author the USD stage.
        omni.usd.get_context().get_selection().set_selected_prim_paths(
            ["/World/OCS2Targets/LeftTarget"], True
        )
        carb.log_warn(
            "[R1PRO OCS2 TARGET] waiting for left_current_pose and "
            "right_current_pose; targets brighten when safe to drag"
        )

    def _current_pose_callback(self, side, pose):
        """Align each target once to measured FK, then leave it user-owned."""
        if self.synced[side]:
            return

        pose = self._normalized_pose(pose)
        if pose is None:
            carb.log_warn(
                f"[R1PRO OCS2 TARGET] ignored invalid {side} current pose"
            )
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
            f"[R1PRO OCS2 TARGET] {side} target READY at measured EE pose "
            f"({pose[0]:.4f}, {pose[1]:.4f}, {pose[2]:.4f}); "
            "select the sphere and press W/E"
        )

    @staticmethod
    def _color(side, ready):
        if side == "left":
            return Gf.Vec3f(0.1, 0.8, 1.0) if ready else Gf.Vec3f(0.08, 0.24, 0.30)
        return Gf.Vec3f(1.0, 0.25, 0.15) if ready else Gf.Vec3f(0.30, 0.10, 0.07)

    @staticmethod
    def _normalized_pose(pose):
        try:
            values = tuple(float(value) for value in pose)
        except (TypeError, ValueError):
            return None
        if len(values) != 7 or not all(math.isfinite(value) for value in values):
            return None
        quaternion_norm = math.sqrt(sum(value * value for value in values[3:]))
        if quaternion_norm < 1.0e-8:
            return None
        return values[:3] + tuple(value / quaternion_norm for value in values[3:])

    def _create_orientation_axes(self, target_path):
        """Add local RGB axes so target orientation is visible in the viewport."""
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
        # Make the selectable prim itself the sphere.  Reading explicit xform
        # ops is stable in Kit's main loop; repeatedly computing a world matrix
        # from a picked child prim can stall Isaac Sim 5.1.
        target = UsdGeom.Sphere.Define(self.stage, target_path)
        target.CreateRadiusAttr(0.045)
        translate_op = target.AddTranslateOp()
        translate_op.Set(
            Gf.Vec3d(pose[0], pose[1], pose[2])
        )
        orient_op = target.AddOrientOp()
        orient_op.Set(
            Gf.Quatf(pose[6], pose[3], pose[4], pose[5])
        )
        color_attr = target.CreateDisplayColorAttr([self._color(side, ready=False)])
        target.CreateDisplayOpacityAttr([0.55])
        self._create_orientation_axes(target_path)
        self.targets[side] = (target, translate_op, orient_op, color_attr)
        self.last_sent[side] = self._read_pose(self.targets[side])
        carb.log_warn(
            f"[R1PRO OCS2 TARGET] {side} target created at {target_path}; "
            "dark color means waiting for measured EE pose"
        )

    @staticmethod
    def _read_pose(target_data):
        _, translate_op, orient_op, _ = target_data
        translation = translate_op.Get(Usd.TimeCode.Default())
        rotation = orient_op.Get(Usd.TimeCode.Default())
        imaginary = rotation.GetImaginary()
        return (
            float(translation[0]), float(translation[1]), float(translation[2]),
            float(imaginary[0]), float(imaginary[1]), float(imaginary[2]),
            float(rotation.GetReal()),
        )

    @staticmethod
    def _changed(a, b):
        position_delta = np.linalg.norm(np.asarray(a[:3]) - np.asarray(b[:3]))
        # q and -q represent the same orientation.
        qa, qb = np.asarray(a[3:]), np.asarray(b[3:])
        quaternion_delta = min(np.linalg.norm(qa - qb), np.linalg.norm(qa + qb))
        return (
            position_delta > TARGET_POSITION_EPSILON_M
            or quaternion_delta > TARGET_QUATERNION_EPSILON
        )

    def _receive_current_poses(self):
        """Drain a bounded number of packets so ROS traffic cannot starve Kit UI."""
        latest = {}
        processed = 0
        for _ in range(MAX_UDP_PACKETS_PER_FRAME):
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
                carb.log_warn("[R1PRO OCS2 TARGET] ignored malformed UDP packet")

        for side, pose in latest.items():
            self._current_pose_callback(side, pose)

        if processed == MAX_UDP_PACKETS_PER_FRAME:
            now = time.monotonic()
            if now - self.last_backlog_warning_time > 2.0:
                carb.log_warn(
                    "[R1PRO OCS2 TARGET] UDP backlog capped to protect Isaac UI"
                )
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
                        f"[R1PRO OCS2 TARGET] {side} target not sent: "
                        "waiting for measured current_pose"
                    )
                    self.last_wait_warning_time[side] = now
                continue
            if now - self.last_publish_time[side] < TARGET_PUBLISH_PERIOD_S:
                continue
            pose = self._normalized_pose(pose)
            if pose is None:
                carb.log_warn(
                    f"[R1PRO OCS2 TARGET] {side} target not sent: invalid pose"
                )
                continue
            packet = json.dumps(
                {"kind": "target", "side": side, "pose": pose},
                separators=(",", ":"),
            ).encode("utf-8")
            self.socket.sendto(packet, self.bridge_address)
            self.last_sent[side] = pose
            self.last_publish_time[side] = now

    def close(self):
        self.socket.close()

# The robot_usds repository references a separate, unpublished/not-cloned
# FiveAges environment payload. Supply only the missing collision floor locally;
# robot geometry, joints, drives and graphs remain the upstream USD composition.
from isaacsim.core.api.objects import GroundPlane

environment = stage.GetPrimAtPath("/World/default_environment")
if not environment.IsValid() or not environment.GetChildren():
    GroundPlane(
        prim_path="/World/GroundPlane",
        name="fiveages_missing_environment_floor",
        size=100.0,
        color=np.array([0.5, 0.5, 0.5]),
    )
    carb.log_warn(
        "[R1PRO FIVEAGES ISAAC] external FiveAges environment payload missing; "
        "created local collision floor /World/GroundPlane"
    )

carb.log_info(
    "[R1PRO FIVEAGES ISAAC] ready; ROS topics: "
    "/isaac/joint_states <-> /isaac/joint_command"
)

target_gizmos = EndEffectorTargetGizmos(stage)
timeline = omni.timeline.get_timeline_interface()
timeline.play()

try:
    while simulation_app.is_running():
        target_gizmos.update()
        simulation_app.update()
finally:
    timeline.stop()
    target_gizmos.close()
    simulation_app.close()
