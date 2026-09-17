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
import sys
import time

import carb
import numpy as np
import omni.timeline
import omni.usd
from pxr import Usd, UsdGeom, UsdPhysics
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from isaac_ee_target_gizmos import EndEffectorTargetGizmos

# This runtime is also executed through runpy by r1pro_vr_isaac_target_bridge.
# In that case sys.path points at the bridge's scripts directory rather than
# this file's directory, so make sibling runtime modules resolvable explicitly.
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))
from isaac_home_pose import HOME_BY_JOINT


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

# The planning URDF permits arm joint4 down to -119 degrees so the standard
# real-robot reset pose (-2.018 rad / -115.62 degrees) is reachable.  Keep the
# independently authored FiveAges USD asset immutable and synchronize its
# running-session limit exactly with the planning model.
original_edit_target = stage.GetEditTarget()
stage.SetEditTarget(stage.GetSessionLayer())
joint4_overrides = []
for prim in stage.Traverse():
    if prim.GetName() not in ("left_joint4", "right_joint4"):
        continue
    joint = UsdPhysics.RevoluteJoint(prim)
    lower_limit = joint.GetLowerLimitAttr()
    if not lower_limit or not lower_limit.IsValid():
        raise RuntimeError(f"Missing physics:lowerLimit on {prim.GetPath()}")
    previous = lower_limit.Get()
    if not lower_limit.Set(-119.0):
        raise RuntimeError(f"Failed to override joint4 lower limit on {prim.GetPath()}")
    joint4_overrides.append((str(prim.GetPath()), previous, lower_limit.Get()))
stage.SetEditTarget(original_edit_target)
if len(joint4_overrides) != 2:
    raise RuntimeError(
        "Expected exactly two arm joint4 prims in shared USD, found "
        f"{len(joint4_overrides)}"
    )
for path, previous, current in joint4_overrides:
    carb.log_warn(
        f"[R1PRO JOINT LIMIT] {path}: lowerLimit {previous} -> {current} deg "
        "(session-only; reset target=-2.018 rad)"
    )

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


class IsaacFixedHomeReset(Node):
    """Apply the fixed real-robot reset pose without involving OCS2."""

    TOLERANCE_RAD = 0.015
    PUBLISH_PERIOD_S = 1.0 / 30.0

    def __init__(self):
        super().__init__("r1pro_isaac_fixed_home_reset")
        self.names = tuple(HOME_BY_JOINT)
        self.positions = tuple(HOME_BY_JOINT.values())
        self.feedback = None
        self.last_publish = 0.0
        self.complete = False
        self._command_publisher = self.create_publisher(
            JointState, "/isaac/joint_command", 10
        )
        self._feedback_subscription = self.create_subscription(
            JointState, "/isaac/joint_states", self._feedback_callback, 20
        )
        carb.log_warn(
            "[R1PRO ISAAC RESET] Applying fixed 18-joint real-robot pose; "
            "OCS2 is not involved"
        )

    def _feedback_callback(self, message):
        values = dict(zip(message.name, message.position))
        if all(name in values and math.isfinite(values[name]) for name in self.names):
            self.feedback = values

    def update(self):
        rclpy.spin_once(self, timeout_sec=0.0)
        if self.complete:
            return
        now = time.monotonic()
        if now - self.last_publish >= self.PUBLISH_PERIOD_S:
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = list(self.names)
            message.position = list(self.positions)
            self._command_publisher.publish(message)
            self.last_publish = now
        if self.feedback is None:
            return
        errors = {
            name: abs(self.feedback[name] - target)
            for name, target in HOME_BY_JOINT.items()
        }
        worst_name = max(errors, key=errors.get)
        if errors[worst_name] <= self.TOLERANCE_RAD:
            self.complete = True
            carb.log_warn(
                "[R1PRO ISAAC RESET] PASS: fixed reset pose reached; "
                f"max_error={errors[worst_name]:.6f} rad joint={worst_name}; "
                "start OCS2 now"
            )

    def close(self):
        self.destroy_node()


# The ArticulationRootAPI lives on the top-level container, but PhysX writes
# motion to the root rigid body below it. Reading the container makes odometry
# stay at zero while the chassis moves and breaks the OCS2 feedback loop.
pose_publisher = BasePoseUdpPublisher(stage, BASE_POSE_PRIM_PATH)
target_gizmos = EndEffectorTargetGizmos(stage)
timeline = omni.timeline.get_timeline_interface()
timeline.play()
rclpy.init()
home_reset = IsaacFixedHomeReset()
carb.log_info(
    f"[R1PRO MOBILE] ready; pose source={BASE_POSE_PRIM_PATH}, "
    f"pose UDP=127.0.0.1:{POSE_UDP_PORT}, "
    "ROS command=/cmd_vel, dual targets=/World/OCS2Targets/{LeftTarget,RightTarget}"
)

try:
    while simulation_app.is_running():
        home_reset.update()
        target_gizmos.update()
        simulation_app.update()
        pose_publisher.update(timeline.get_current_time())
finally:
    timeline.stop()
    home_reset.close()
    if rclpy.ok():
        rclpy.shutdown()
    target_gizmos.close()
    pose_publisher.close()
    simulation_app.close()
