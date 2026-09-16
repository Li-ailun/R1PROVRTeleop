#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/source_env.sh"

python3 - <<'PY'
from types import SimpleNamespace
from unittest.mock import patch

from rclpy.node import Node
from r1pro_real_bridge.vr_target_bridge import RealVrTargetBridge

class Publisher:
    def publish(self, _message):
        pass

with patch.object(Node, "__init__", return_value=None), \
     patch.object(RealVrTargetBridge, "declare_parameter"), \
     patch.object(RealVrTargetBridge, "get_parameter",
                  return_value=SimpleNamespace(value=20.0)), \
     patch.object(RealVrTargetBridge, "create_publisher",
                  side_effect=lambda *args: Publisher()), \
     patch.object(RealVrTargetBridge, "create_subscription"), \
     patch.object(RealVrTargetBridge, "create_timer"):
    node = RealVrTargetBridge()

assert set(node.target_publishers) == {"left", "right", "body"}
print("VR target node construction OK")
PY
