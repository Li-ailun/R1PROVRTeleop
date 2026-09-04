#!/usr/bin/env python3
"""Inspect the shared R1 Pro stage for base-control OmniGraph connections."""

import os
import time

from isaacsim import SimulationApp


simulation_app = SimulationApp(
    {"headless": True, "extra_args": ["--enable", "isaacsim.ros2.bridge"]}
)

import omni.usd


stage_path = os.environ.get("R1PRO_SHARED_USD", "")
if not stage_path or not os.path.isfile(stage_path):
    raise RuntimeError(f"R1PRO_SHARED_USD is not a file: {stage_path!r}")

context = omni.usd.get_context()
if not context.open_stage(stage_path):
    raise RuntimeError(f"Could not open stage: {stage_path}")

deadline = time.monotonic() + 120.0
while context.get_stage_loading_status()[2] > 0:
    simulation_app.update()
    if time.monotonic() > deadline:
        raise TimeoutError(f"Timed out loading stage: {stage_path}")

for _ in range(10):
    simulation_app.update()

stage = context.get_stage()
keywords = (
    "cmd_vel",
    "twist",
    "wheel",
    "steer",
    "desired_linear",
    "desired_angular",
    "joint",
    "topicname",
)

print(f"STAGE={stage_path}")
matched_prims = 0
for prim in stage.Traverse():
    prim_path = str(prim.GetPath())
    prim_match = any(word in prim_path.lower() for word in keywords)
    lines = []
    for attr in prim.GetAttributes():
        attr_path = str(attr.GetPath())
        try:
            value = attr.Get()
        except Exception as exc:  # diagnostic only
            value = f"<error: {exc}>"
        connections = [str(path) for path in attr.GetConnections()]
        text = f"{attr_path}={value!r}"
        if connections:
            text += f" connections={connections!r}"
        if prim_match or any(word in text.lower() for word in keywords):
            lines.append(text)
    if lines:
        matched_prims += 1
        print(f"PRIM {prim_path} type={prim.GetTypeName()!r}")
        for line in lines:
            print(f"  {line}")

print(f"MATCHED_PRIMS={matched_prims}")
simulation_app.close()
