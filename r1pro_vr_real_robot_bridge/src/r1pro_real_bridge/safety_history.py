"""Bounded pre-fault history capture for real-robot safety analysis."""

from collections import deque
from datetime import datetime, timezone
import json
from pathlib import Path


class SafetyHistoryRecorder:
    def __init__(self, directory, duration_sec, sample_rate_hz):
        capacity = max(1, int(float(duration_sec) * float(sample_rate_hz)))
        self.directory = Path(directory)
        self.samples = deque(maxlen=capacity)
        self.dump_path = None

    def append(self, sample):
        if self.dump_path is None:
            self.samples.append(dict(sample))

    def dump(self, event):
        if self.dump_path is not None:
            return self.dump_path
        self.directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        self.dump_path = self.directory / f"hardware_error_{stamp}.jsonl"
        with self.dump_path.open("x", encoding="utf-8") as stream:
            stream.write(json.dumps({
                "record_type": "hardware_blockage_event",
                "event": dict(event),
            }, ensure_ascii=False) + "\n")
            for sample in self.samples:
                stream.write(json.dumps({
                    "record_type": "prefault_sample",
                    "sample": sample,
                }, ensure_ascii=False) + "\n")
        return self.dump_path
