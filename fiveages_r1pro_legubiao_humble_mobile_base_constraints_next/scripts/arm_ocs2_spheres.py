#!/usr/bin/env python3
"""Enter OCS2; the bridge opens cached left/right/body targets as one triple."""

import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int32


FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class DirectOcs2Entry(Node):
    def __init__(self):
        super().__init__("r1pro_direct_ocs2_entry")
        self.fsm = None
        self.fsm_pub = self.create_publisher(Int32, "/fsm_command", 10)
        self.fsm_sub = self.create_subscription(
            Int32, "/fsm_state", lambda msg: setattr(self, "fsm", msg.data), FSM_QOS
        )

    def wait_for(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(description)
            rclpy.spin_once(self, timeout_sec=0.05)

    def publish_fsm(self, value):
        message = Int32()
        message.data = value
        for _ in range(10):
            self.fsm_pub.publish(message)
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    # Retain --direct for compatibility with existing launch commands.  Direct
    # mode is now the only behavior.
    parser = argparse.ArgumentParser()
    parser.add_argument("--direct", action="store_true")
    parser.parse_args()

    rclpy.init()
    node = DirectOcs2Entry()
    try:
        deadline = time.monotonic() + 30.0
        while node.fsm != 3:
            if time.monotonic() >= deadline:
                raise TimeoutError("controller did not confirm fsm_state=3")
            node.publish_fsm(3)
            rclpy.spin_once(node, timeout_sec=0.15)
        print("[PASS] fsm_state=3; BODY_TRACKING three-target OCS2 control is active", flush=True)
    except Exception as error:
        print(f"[FAIL] {error}", flush=True)
        raise SystemExit(1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
