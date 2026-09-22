import json
import tempfile
import unittest
from pathlib import Path

from r1pro_real_bridge.safety_history import SafetyHistoryRecorder


class SafetyHistoryRecorderTests(unittest.TestCase):
    def test_keeps_only_configured_prefault_window_and_dumps_event(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = SafetyHistoryRecorder(directory, duration_sec=2.0,
                                             sample_rate_hz=2.0)
            for index in range(7):
                recorder.append({"index": index})
            path = recorder.dump({"component": "torso", "joint": "w1"})
            lines = [json.loads(line) for line in Path(path).read_text().splitlines()]

        self.assertEqual(lines[0]["record_type"], "hardware_blockage_event")
        self.assertEqual(lines[0]["event"]["joint"], "w1")
        self.assertEqual([item["sample"]["index"] for item in lines[1:]],
                         [3, 4, 5, 6])

    def test_dump_occurs_only_once(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = SafetyHistoryRecorder(directory, 1.0, 10.0)
            recorder.append({"value": 1})
            first = recorder.dump({"joint": "w1"})
            second = recorder.dump({"joint": "w2"})
            self.assertEqual(first, second)
            self.assertEqual(len(list(Path(directory).glob("hardware_error_*.jsonl"))), 1)


if __name__ == "__main__":
    unittest.main()
