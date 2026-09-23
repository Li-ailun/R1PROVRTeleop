"""Terminate the owning OCS2 supervisor on a latched hardware error."""

import os
import signal

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


STOP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SupervisorStopRequest:
    """One-shot SIGTERM request for the shell supervising one OCS2 launch."""

    def __init__(self, supervisor_pid, kill_fn=os.kill):
        self.supervisor_pid = int(supervisor_pid)
        self.kill_fn = kill_fn
        self.triggered = False

    def trigger(self):
        if self.triggered:
            return False
        self.triggered = True
        self.kill_fn(self.supervisor_pid, signal.SIGTERM)
        return True


class Ocs2EmergencyStopWatchdog(Node):
    def __init__(self):
        super().__init__("r1pro_ocs2_emergency_stop_watchdog")
        self.declare_parameter("supervisor_pid", 0)
        supervisor_pid = int(self.get_parameter("supervisor_pid").value)
        if supervisor_pid <= 1:
            raise ValueError("supervisor_pid must identify start_ocs2.sh")
        self.stop_request = SupervisorStopRequest(supervisor_pid)
        self.create_subscription(
            Bool, "/r1pro/real/ocs2_emergency_stop", self.stop_cb, STOP_QOS)

    def stop_cb(self, message):
        if not message.data or self.stop_request.triggered:
            return
        self.get_logger().fatal(
            "\033[91m[OCS2 EMERGENCY STOP] Hardware error request received; "
            "terminating the OCS2 supervisor now.\033[0m")
        self.stop_request.trigger()


def main():
    rclpy.init()
    node = Ocs2EmergencyStopWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
