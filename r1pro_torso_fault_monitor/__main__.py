"""ROS 2 adapter. No OCS2, VR, motion or process-control dependencies."""

import json

import rclpy
from hdas_msg.msg import FeedbackStatus
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, String

from .guard import TorsoFaultGuard


class TorsoFaultMonitor(Node):
    def __init__(self):
        super().__init__("r1pro_torso_fault_monitor")
        self.guard = TorsoFaultGuard(self.declare_parameter("timeout_sec", 3.0).value)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.stop_pub = self.create_publisher(Bool, "/r1pro/torso_fault/stop", qos)
        self.status_pub = self.create_publisher(String, "/r1pro/torso_fault/status", qos)
        self.source = self.create_subscription(
            FeedbackStatus, "/hdas/feedback_status_torso", self.receive, qos_profile_sensor_data)
        self.previous = None
        self.report(self.guard.status())
        self.create_timer(0.5, self.check_stream, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive(self, msg):
        # Send the stop before serializing diagnostics or writing terminal output.
        if self.guard.update(msg):
            self.stop_pub.publish(Bool(data=True))
        report = self.guard.status()
        if report["state"] == "OK" and not report["stop_requested"]:
            self.stop_pub.publish(Bool(data=False))
        self.report(report)

    def check_stream(self):
        report = self.guard.status()
        if report["state"] in ("WAITING", "STALE"):
            if report["stop_requested"]:
                self.stop_pub.publish(Bool(data=True))
            self.report(report)

    def report(self, report):
        self.status_pub.publish(String(data=json.dumps(report, ensure_ascii=False)))
        state = report["state"]
        faults = [item for item in report["errors"] if item["error_code"] != 0]
        key = (state, faults)
        if key == self.previous:
            return
        self.previous = key
        if state == "FAULT":
            details = ", ".join(
                f"{item['name']} error_code={item['error_code']} "
                f"description={'|'.join(item['error_description']) or 'UNSPECIFIED'}"
                for item in faults)
            self.get_logger().error(f"[TORSO STOP] {details} (latched)")
        elif state == "OK":
            self.get_logger().info(f"[TORSO OK] stop_requested={report['stop_requested']}")
        else:
            self.get_logger().warning(
                f"[TORSO {state}] {self.source.topic_name} stop_requested={report['stop_requested']}")


def main():
    rclpy.init()
    try:
        monitor = TorsoFaultMonitor()
        try:
            rclpy.spin(monitor)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            monitor.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
