#!/usr/bin/env python3
"""Enter OCS2; the bridge opens cached left/right/body targets as one triple."""

import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int32


FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ENTRY_FSM_SEQUENCE = (2, 3)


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
        deadline = time.monotonic() + 5.0
        while self.fsm != value:
            if time.monotonic() >= deadline:
                raise TimeoutError(f"controller did not enter fsm_state={value}")
            self.fsm_pub.publish(message)
            rclpy.spin_once(self, timeout_sec=0.10)


def main():
    # Retain --direct for compatibility with existing launch commands.  The
    # Isaac has already applied the fixed 18-joint reset pose. OCS2 only
    # captures that measured pose through HOLD and then starts tracking.
    parser = argparse.ArgumentParser()
    parser.add_argument("--direct", action="store_true")
    parser.parse_args()

    rclpy.init()
    node = DirectOcs2Entry()
    try:
        node.wait_for(lambda: node.fsm is not None, 15.0, "missing FSM feedback")
        for state in ENTRY_FSM_SEQUENCE:
            node.publish_fsm(state)
            node.wait_for(lambda state=state: node.fsm == state, 5.0,
                          f"controller did not enter fsm_state={state}")
            if state == 2:
                print("[PASS] fsm_state=2 HOLD captured Isaac reset pose", flush=True)
        node.wait_for(lambda: node.fsm == 3, 10.0,
                      "controller did not confirm fsm_state=3 after HOLD")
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
