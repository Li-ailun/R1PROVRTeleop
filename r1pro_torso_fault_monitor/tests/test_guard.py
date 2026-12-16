"""Run without ROS or a robot, using the HDAS message fields."""

from types import SimpleNamespace
import unittest

from r1pro_torso_fault_monitor import TorsoFaultGuard


def status():
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1797318936, nanosec=258475540)),
        name_id="TORSO_ERROR",
        errors=[SimpleNamespace(name=f"w{i}", error_code=0, error_description=[])
                for i in range(1, 5)])


class TestTorsoFaultGuard(unittest.TestCase):
    def setUp(self):
        self.guard = TorsoFaultGuard()

    def test_group_name_and_description_alone_do_not_trigger(self):
        msg = status()
        msg.errors[0].error_description = ["BOARD_OVER_TEMPERATURE"]
        self.assertFalse(self.guard.update(msg))
        self.assertEqual(self.guard.status()["state"], "OK")
        self.assertEqual(len(self.guard.status()["errors"]), 4)

    def test_board_over_temperature_latches_on_first_frame(self):
        msg = status()
        msg.errors[0].error_code = 8192
        msg.errors[0].error_description = ["BOARD_OVER_TEMPERATURE"]
        self.assertTrue(self.guard.update(msg))
        self.assertEqual(self.guard.status()["state"], "FAULT")
        msg.errors[0].error_code = 0
        msg.errors[0].error_description.clear()
        msg.header.stamp.sec += 1
        self.assertTrue(self.guard.update(msg))
        report = self.guard.status()
        self.assertEqual(report["state"], "OK")
        self.assertTrue(report["stop_requested"])
        self.assertEqual(report["first_fault"], {
            "stamp": {"sec": 1797318936, "nanosec": 258475540},
            "name_id": "TORSO_ERROR",
            "errors": [{"name": "w1", "error_code": 8192,
                        "error_description": ["BOARD_OVER_TEMPERATURE"]}]})

    def test_each_joint_can_request_stop_without_description(self):
        for i, code in enumerate((1, 131072, 139264, 4294967295)):
            with self.subTest(joint=i + 1):
                guard = TorsoFaultGuard()
                msg = status()
                msg.errors[i].error_code = code
                self.assertTrue(guard.update(msg))
                self.assertEqual(guard.status()["first_fault"]["errors"][0]["error_code"], code)

    def test_all_faults_in_first_frame_and_new_faults_remain_visible(self):
        msg = status()
        msg.errors[1].error_code = 131072
        msg.errors[1].error_description = ["BLOCKAGE_PROTECTION"]
        msg.errors[3].error_code = 9
        msg.errors[3].error_description = ["A", "B"]
        self.assertTrue(self.guard.update(msg))
        second = status()
        second.errors[2].error_code = 17
        self.assertTrue(self.guard.update(second))
        report = self.guard.status()
        self.assertEqual(report["errors"][2]["error_code"], 17)
        faults = report["first_fault"]["errors"]
        self.assertEqual([f["name"] for f in faults], ["w2", "w4"])
        self.assertEqual(faults[1]["error_description"], ["A", "B"])

    def test_no_feedback_or_incomplete_feedback_is_never_healthy(self):
        self.assertEqual(self.guard.status()["state"], "WAITING")
        msg = status()
        msg.errors[2].name = "w1"
        self.assertFalse(self.guard.update(msg))
        self.assertEqual(self.guard.status()["state"], "INCOMPLETE")
        msg.errors.clear()
        self.assertFalse(self.guard.update(msg))
        self.assertEqual(self.guard.status()["state"], "INCOMPLETE")

    def test_partial_and_unexpected_names_cannot_hide_a_nonzero_code(self):
        msg = status()
        msg.name_id = ""
        msg.errors = [SimpleNamespace(name="aux", error_code=4, error_description=[])]
        self.assertTrue(self.guard.update(msg))
        self.assertEqual(self.guard.status()["state"], "FAULT")

    def test_staleness_does_not_raise_or_clear_hardware_stop(self):
        guard = TorsoFaultGuard(timeout_sec=3.0)
        msg = status()
        guard.update(msg, now=50.0)
        self.assertEqual(guard.status(now=52.9)["state"], "OK")
        self.assertEqual(guard.status(now=53.0)["state"], "STALE")
        self.assertFalse(guard.status(now=53.0)["stop_requested"])
        msg.errors[0].error_code = 1
        guard.update(msg, now=54.0)
        self.assertEqual(guard.status(now=58.0)["state"], "STALE")
        self.assertTrue(guard.status(now=58.0)["stop_requested"])

    def test_invalid_monitoring_interval_is_rejected(self):
        for timeout in (0, -1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                TorsoFaultGuard(timeout_sec=timeout)
