"""Example consumer. Requires only ROS 2 rclpy + std_msgs. Exits itself on stop."""

import sys
from threading import Event

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


def main():
    stop = Event()

    def on_stop(msg):
        if msg.data:
            # Never clear this event on a later False or a monitor restart.
            stop.set()

    rclpy.init()
    node = rclpy.create_node("torso_stop_example")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Bool, "/r1pro/torso_fault/stop", on_stop, qos)
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
        if stop.is_set():
            # Replace this with your application's own stop and cleanup path.
            print("[TORSO STOP] Received a stop request. Exiting.", file=sys.stderr, flush=True)
            return 2
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
