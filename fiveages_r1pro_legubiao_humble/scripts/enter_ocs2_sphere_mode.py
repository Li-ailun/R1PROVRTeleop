#!/usr/bin/env python3
"""Reliably switch the fixed-base controller to OCS2 sphere mode."""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int32


FSM_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Ocs2Entry(Node):
    def __init__(self):
        super().__init__("r1pro_fixed_base_ocs2_entry")
        self.fsm = None
        self.publisher = self.create_publisher(Int32, "/fsm_command", 10)
        self.subscription = self.create_subscription(
            Int32, "/fsm_state", lambda msg: setattr(self, "fsm", msg.data), FSM_QOS
        )

    def wait_for(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(description)
            rclpy.spin_once(self, timeout_sec=0.05)

    def enter(self):
        self.wait_for(lambda: self.fsm is not None, 20.0, "no /fsm_state feedback")
        if self.fsm == 3:
            return
        message = Int32(data=3)
        for _ in range(10):
            self.publisher.publish(message)
            rclpy.spin_once(self, timeout_sec=0.02)
        self.wait_for(lambda: self.fsm == 3, 15.0, "controller did not enter OCS2")


def main():
    rclpy.init()
    node = Ocs2Entry()
    try:
        node.enter()
        print("[PASS] fsm_state=3; fixed-base dual-sphere control is active", flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
