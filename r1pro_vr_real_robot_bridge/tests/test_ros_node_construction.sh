#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/source_env.sh"

python3 - <<'PY'
from types import SimpleNamespace
from unittest.mock import patch

from rclpy.node import Node
from r1pro_real_bridge.gripper_adapter import RealGripperAdapter
from r1pro_real_bridge.vr_target_bridge import RealVrTargetBridge

class Publisher:
    def publish(self, _message):
        pass

with patch.object(Node, "__init__", return_value=None), \
     patch.object(RealVrTargetBridge, "declare_parameter"), \
     patch.object(RealVrTargetBridge, "get_parameter",
                  return_value=SimpleNamespace(value=20.0)), \
     patch.object(RealVrTargetBridge, "get_logger",
                  return_value=SimpleNamespace(info=lambda *_: None)), \
     patch.object(RealVrTargetBridge, "create_publisher",
                  side_effect=lambda *args: Publisher()), \
     patch.object(RealVrTargetBridge, "create_subscription"), \
     patch.object(RealVrTargetBridge, "create_timer"):
    node = RealVrTargetBridge()

assert set(node.target_publishers) == {"left", "right", "body"}
print("VR target node construction OK")

parameter_values = {
    "motion_enabled": False,
    "dry_run": True,
    "closed_threshold": 50.0,
    "open_threshold": 50.0,
    "closed_target": 0.0,
    "open_target": 100.0,
    "feedback_timeout_sec": 0.25,
    "command_rate_hz": 30.0,
    "command_timeout_sec": 3.0,
}
with patch.object(Node, "__init__", return_value=None), \
     patch.object(RealGripperAdapter, "declare_parameter"), \
     patch.object(RealGripperAdapter, "get_parameter",
                  side_effect=lambda name: SimpleNamespace(value=parameter_values[name])), \
     patch.object(RealGripperAdapter, "create_publisher",
                  side_effect=lambda *args: Publisher()), \
     patch.object(RealGripperAdapter, "create_subscription"), \
     patch.object(RealGripperAdapter, "create_timer"):
    grippers = RealGripperAdapter()

assert set(grippers.controllers) == {"left", "right"}
assert set(grippers.command_publishers) == {"left", "right"}
print("Gripper adapter node construction OK")
PY
