#!/usr/bin/env python3
"""Run the shared R1 Pro USD and export its articulation-root pose over UDP."""

from isaacsim import SimulationApp


simulation_app = SimulationApp(
    {"headless": False, "extra_args": ["--enable", "isaacsim.ros2.bridge"]}
)

import json
import math
import os
from pathlib import Path
import socket
import time

import carb
import numpy as np
import omni.timeline
import omni.usd
from pxr import Usd, UsdGeom

from isaac_ee_target_gizmos import EndEffectorTargetGizmos


STAGE = Path(os.environ.get("R1PRO_SHARED_USD", ""))
ROBOT_PRIM_PATH = "/World/Galaxea_R1_Pro"
BASE_POSE_PRIM_PATH = "/World/Galaxea_R1_Pro/base_link"
POSE_UDP_PORT = int(os.environ.get("R1PRO_BASE_POSE_UDP_PORT", "49155"))
POSE_PUBLISH_PERIOD_S = 1.0 / 30.0
STEERING_SCRIPT = Path(__file__).with_name("steering_wheel_controller_mobile.py")

if not STAGE.is_file():
    raise RuntimeError(f"Shared R1 Pro stage does not exist: {STAGE}")

context = omni.usd.get_context()
if not context.open_stage(str(STAGE)):
    raise RuntimeError(f"Failed to open shared R1 Pro stage: {STAGE}")

deadline = time.monotonic() + 120.0
while context.get_stage_loading_status()[2] > 0:
    simulation_app.update()
    if time.monotonic() > deadline:
        raise TimeoutError(f"Timed out loading shared stage: {STAGE}")

for _ in range(10):
    simulation_app.update()

stage = context.get_stage()
robot_prim = stage.GetPrimAtPath(ROBOT_PRIM_PATH)
if not robot_prim.IsValid():
    raise RuntimeError(f"Missing R1 Pro articulation prim: {ROBOT_PRIM_PATH}")
if not UsdGeom.Xformable(robot_prim):
    raise RuntimeError(f"R1 Pro prim is not Xformable: {ROBOT_PRIM_PATH}")
base_pose_prim = stage.GetPrimAtPath(BASE_POSE_PRIM_PATH)
if not base_pose_prim.IsValid() or not UsdGeom.Xformable(base_pose_prim):
    raise RuntimeError(f"Missing R1 Pro moving base link: {BASE_POSE_PRIM_PATH}")

required_graph = stage.GetPrimAtPath(
    "/World/Galaxea_R1_Pro/Graph/steering_wheel_controller"
)
if not required_graph.IsValid():
    raise RuntimeError("Shared USD does not contain the FiveAges steering controller")

# Override the embedded 0.1 command deadzone in the anonymous session layer.
# This changes only the running stage; the shared USD on disk remains untouched.
script_prim = None
for candidate in (
    "/World/Galaxea_R1_Pro/Graph/steering_wheel_controller/"
    "steering_wheel_controller/script_node",
    "/World/Galaxea_R1_Pro/Graph/steering_wheel_controller/script_node",
):
    prim = stage.GetPrimAtPath(candidate)
    if prim.IsValid() and prim.GetAttribute("inputs:script").IsValid():
        script_prim = prim
        break
script_attribute = script_prim.GetAttribute("inputs:script") if script_prim else None
if not script_attribute or not script_attribute.IsValid():
    raise RuntimeError("Could not locate steering controller inputs:script attribute")
if not STEERING_SCRIPT.is_file():
    raise RuntimeError(f"Missing runtime steering script: {STEERING_SCRIPT}")
original_edit_target = stage.GetEditTarget()
stage.SetEditTarget(stage.GetSessionLayer())
script_attribute.Set(STEERING_SCRIPT.read_text(encoding="utf-8"))
stage.SetEditTarget(original_edit_target)
carb.log_info(
    "[R1PRO MOBILE] installed session-only steering controller override "
    "(deadzone=0.001); shared USD was not modified"
)

# The pruned upstream scene references an unavailable external environment.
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
        "[R1PRO MOBILE] external environment payload missing; created collision floor"
    )


class BasePoseUdpPublisher:
    def __init__(self, usd_stage, prim_path):
        self.stage = usd_stage
        self.prim_path = prim_path
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.destination = ("127.0.0.1", POSE_UDP_PORT)
        self.last_publish = 0.0
        self.sequence = 0

    def read_world_pose(self):
        prim = self.stage.GetPrimAtPath(self.prim_path)
        matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        )
        translation = matrix.ExtractTranslation()
        quaternion = matrix.ExtractRotationQuat()
        imaginary = quaternion.GetImaginary()
        pose = (
            float(translation[0]),
            float(translation[1]),
            float(translation[2]),
            float(imaginary[0]),
            float(imaginary[1]),
            float(imaginary[2]),
            float(quaternion.GetReal()),
        )
        if not all(math.isfinite(value) for value in pose):
            return None
        norm = math.sqrt(sum(value * value for value in pose[3:]))
        if norm < 1.0e-9:
            return None
        return pose[:3] + tuple(value / norm for value in pose[3:])

    def update(self, sim_time):
        now = time.monotonic()
        if now - self.last_publish < POSE_PUBLISH_PERIOD_S:
            return
        pose = self.read_world_pose()
        if pose is None:
            carb.log_warn("[R1PRO MOBILE] ignored invalid articulation-root pose")
            return
        packet = json.dumps(
            {
                "kind": "base_pose",
                "sequence": self.sequence,
                "sim_time": float(sim_time),
                "pose": pose,
            },
            separators=(",", ":"),
        ).encode("utf-8")
        self.socket.sendto(packet, self.destination)
        self.sequence += 1
        self.last_publish = now

    def close(self):
        self.socket.close()


# The ArticulationRootAPI lives on the top-level container, but PhysX writes
# motion to the root rigid body below it. Reading the container makes odometry
# stay at zero while the chassis moves and breaks the OCS2 feedback loop.
pose_publisher = BasePoseUdpPublisher(stage, BASE_POSE_PRIM_PATH)
target_gizmos = EndEffectorTargetGizmos(stage)
timeline = omni.timeline.get_timeline_interface()
timeline.play()
carb.log_info(
    f"[R1PRO MOBILE] ready; pose source={BASE_POSE_PRIM_PATH}, "
    f"pose UDP=127.0.0.1:{POSE_UDP_PORT}, "
    "ROS command=/cmd_vel, dual targets=/World/OCS2Targets/{LeftTarget,RightTarget}"
)

try:
    while simulation_app.is_running():
        target_gizmos.update()
        simulation_app.update()
        pose_publisher.update(timeline.get_current_time())
finally:
    timeline.stop()
    target_gizmos.close()
    pose_publisher.close()
    simulation_app.close()
