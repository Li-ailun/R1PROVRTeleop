"""Only run in a separate localhost domain. Every test topic has a unique name."""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import unittest
import uuid


ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(os.getenv("ROS_LOCALHOST_ONLY") == "1" and os.getenv("ROS_DOMAIN_ID") == "97",
                     "run with the isolated ROS environment described in README.md")
class TestRosMonitor(unittest.TestCase):
    def test_other_program_exits_on_retained_stop_without_hdas(self):
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Bool

        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        node = rclpy.create_node("test_stop_request")
        self.addCleanup(node.destroy_node)
        topic = "/test_torso_" + uuid.uuid4().hex + "/stop"
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pub = node.create_publisher(Bool, topic, qos)
        pub.publish(Bool(data=True))
        result = subprocess.run([
            sys.executable, str(ROOT / "example_stop.py"),
            "--ros-args", "-r", "/r1pro/torso_fault/stop:=" + topic,
        ], timeout=8, capture_output=True, text=True)
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn("TORSO STOP", result.stderr)

    def test_stop_is_latched_and_reported_to_late_clients(self):
        import rclpy
        from hdas_msg.msg import FeedbackStatus, FeedbackStatusDetail
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from std_msgs.msg import Bool, String

        prefix = "/test_torso_" + uuid.uuid4().hex
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        node = rclpy.create_node("test_torso_consumer")
        self.addCleanup(node.destroy_node)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        source = node.create_publisher(FeedbackStatus, prefix + "/raw", qos_profile_sensor_data)
        stops, reports = [], []
        node.create_subscription(Bool, prefix + "/stop", lambda m: stops.append(m.data), qos)
        node.create_subscription(String, prefix + "/status", lambda m: reports.append(json.loads(m.data)), qos)
        process = subprocess.Popen([
            str(ROOT / "start.sh"), "--ros-args",
            "-r", "/hdas/feedback_status_torso:=" + prefix + "/raw",
            "-r", "/r1pro/torso_fault/stop:=" + prefix + "/stop",
            "-r", "/r1pro/torso_fault/status:=" + prefix + "/status",
            "-p", "timeout_sec:=1.0",
        ])

        def wait_for(condition, what, timeout=5.0):
            until = time.monotonic() + timeout
            while not condition():
                self.assertIsNone(process.poll(), "monitor exited during " + what)
                self.assertLess(time.monotonic(), until,
                                f"timeout during {what}, stops={stops[-3:]}, reports={reports[-1:]}")
                rclpy.spin_once(node, timeout_sec=0.03)

        try:
            wait_for(lambda: reports and source.get_subscription_count(), "discovery", 10.0)
            self.assertEqual(reports[-1]["state"], "WAITING")
            self.assertFalse(stops)
            msg = FeedbackStatus(name_id="TORSO_ERROR", errors=[
                FeedbackStatusDetail(name=f"w{i}") for i in range(1, 5)])
            source.publish(msg)
            wait_for(lambda: stops and reports[-1]["state"] == "OK", "healthy frame")
            self.assertEqual(stops[-1], False)
            wait_for(lambda: reports[-1]["state"] == "STALE", "input lost")
            self.assertNotIn(True, stops)

            msg.header.stamp.sec = 1797318936
            msg.header.stamp.nanosec = 258475540
            msg.errors[0].error_code = 8192
            msg.errors[0].error_description = ["BOARD_OVER_TEMPERATURE"]
            msg.errors[3].error_code = 131072
            source.publish(msg)
            wait_for(lambda: True in stops and reports[-1]["state"] == "FAULT", "one faulty frame")
            self.assertEqual([item["name"] for item in reports[-1]["first_fault"]["errors"]],
                             ["w1", "w4"])
            msg.errors[0].error_code = msg.errors[3].error_code = 0
            msg.errors[0].error_description = []
            source.publish(msg)
            wait_for(lambda: reports[-1]["state"] == "OK", "recovery")
            self.assertTrue(reports[-1]["stop_requested"])
            self.assertEqual(reports[-1]["first_fault"]["errors"][0]["error_code"], 8192)
            late = []
            node.create_subscription(Bool, prefix + "/stop", lambda m: late.append(m.data), qos)
            wait_for(lambda: late and reports[-1]["state"] == "STALE", "late subscriber")
            self.assertTrue(all(late))
            self.assertTrue(all(stops[stops.index(True):]))
            self.assertTrue(reports[-1]["stop_requested"])
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=5)
        self.assertEqual(process.returncode, 0)
