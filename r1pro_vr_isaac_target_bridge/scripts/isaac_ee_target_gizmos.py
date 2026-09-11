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


class EndEffectorTargetGizmos(module.EndEffectorTargetGizmos):
    """Accept measured-pose sync and external VR target packets on one socket."""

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

