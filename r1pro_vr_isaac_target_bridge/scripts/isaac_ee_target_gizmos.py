"""VR-drivable variant of the frozen baseline's three Isaac target gizmos."""

import importlib.util
import json
import os
import time
from pathlib import Path

import carb
from pxr import Gf


BASELINE = Path(os.environ["R1PRO_WBC_BASELINE"])
UPSTREAM = BASELINE / "scripts/isaac_ee_target_gizmos.py"
spec = importlib.util.spec_from_file_location("_frozen_target_gizmos", UPSTREAM)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

# VrPose is continuous and noisy. Publishing every viewport change at the
# frozen mouse-gizmo rate repeatedly rebuilds the controller's MoveL reference.
target_rate_hz = float(os.environ.get("R1PRO_VR_OCS2_TARGET_RATE_HZ", "5.0"))
if target_rate_hz <= 0.0:
    raise RuntimeError("R1PRO_VR_OCS2_TARGET_RATE_HZ must be positive")
module.PUBLISH_PERIOD_S = 1.0 / target_rate_hz


class EndEffectorTargetGizmos(module.EndEffectorTargetGizmos):
    """Accept measured-pose sync and external VR target packets on one socket."""

    def __init__(self, stage):
        super().__init__(stage)
        carb.log_warn(
            f"[R1PRO VR TARGET] visual tracking live; "
            f"OCS2 target sample rate={target_rate_hz:.1f} Hz"
        )

    def _receive_current_poses(self):
        current = {}
        driven = {}
        processed = 0
        for _ in range(module.MAX_PACKETS_PER_FRAME):
            try:
                payload, _ = self.socket.recvfrom(4096)
            except BlockingIOError:
                break
            processed += 1
            try:
                message = json.loads(payload.decode("utf-8"))
                side = message.get("side")
                if side not in self.current:
                    continue
                if message.get("kind") == "current":
                    current[side] = message.get("pose")
                elif message.get("kind") == "vr_target":
                    driven[side] = message.get("pose")
            except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError):
                carb.log_warn("[R1PRO VR TARGET] ignored malformed UDP packet")

        for side, pose in current.items():
            self._sync_from_current_pose(side, pose)

        for side, raw_pose in driven.items():
            pose = self._normalized_pose(raw_pose)
            if pose is None or not self.synced[side]:
                continue
            target, translate_op, orient_op, _, = self.targets[side]
            translate_op.Set(Gf.Vec3d(*pose[:3]))
            orient_op.Set(Gf.Quatf(pose[6], *pose[3:6]))

        if processed == module.MAX_PACKETS_PER_FRAME:
            now = time.monotonic()
            if now - self.last_backlog_warning_time > 2.0:
                carb.log_warn("[R1PRO VR TARGET] UDP backlog capped")
                self.last_backlog_warning_time = now
