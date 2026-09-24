"""ROS-independent mode-0 x-velocity event segmentation and CSV writing."""

import csv
from pathlib import Path


class Mode0EventWriter:
    """Write one CSV per mode-0 interval initiated by nonzero x velocity."""

    SUMMARY_FIELDS = (
        "event_index", "event_file", "start_monotonic_sec",
        "end_monotonic_sec", "duration_sec", "samples", "end_reason",
    )

    def __init__(self, output_dir, fieldnames, zero_settle_sec=0.5):
        self.output_dir = Path(output_dir).expanduser().resolve()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.fieldnames = tuple(fieldnames)
        self.zero_settle_sec = float(zero_settle_sec)
        if self.zero_settle_sec < 0.0:
            raise ValueError("zero_settle_sec must be non-negative")
        self.event_files = []
        self.active = False
        self.zero_since = None
        self.event_index = 0
        self.event_start = None
        self.event_samples = 0
        self.event_stream = None
        self.event_writer = None
        self.summary_stream = (self.output_dir / "events.csv").open(
            "w", newline="", encoding="utf-8", buffering=1)
        self.summary_writer = csv.DictWriter(
            self.summary_stream, fieldnames=self.SUMMARY_FIELDS)
        self.summary_writer.writeheader()

    def observe(self, control_mode, x_vel, now):
        now = float(now)
        if int(control_mode) != 0:
            if self.active:
                self._finish(now, "mode_exit")
            self.zero_since = None
            return

        if float(x_vel) != 0.0:
            self.zero_since = None
            if not self.active:
                self._start(now)
            return

        if not self.active:
            return
        if self.zero_since is None:
            self.zero_since = now
        elif now - self.zero_since >= self.zero_settle_sec:
            self._finish(now, "x_vel_zero_settled")

    def write(self, row):
        if not self.active:
            return False
        self.event_writer.writerow(row)
        self.event_samples += 1
        return True

    def close(self, now):
        if self.active:
            self._finish(float(now), "shutdown")
        if not self.summary_stream.closed:
            self.summary_stream.flush()
            self.summary_stream.close()

    def _start(self, now):
        self.event_index += 1
        path = self.output_dir / f"event_{self.event_index:03d}.csv"
        self.event_stream = path.open(
            "w", newline="", encoding="utf-8", buffering=1)
        self.event_writer = csv.DictWriter(
            self.event_stream, fieldnames=self.fieldnames,
            extrasaction="ignore")
        self.event_writer.writeheader()
        self.event_files.append(path)
        self.event_start = now
        self.event_samples = 0
        self.active = True

    def _finish(self, now, reason):
        self.event_stream.flush()
        self.event_stream.close()
        self.summary_writer.writerow({
            "event_index": self.event_index,
            "event_file": self.event_files[-1].name,
            "start_monotonic_sec": self.event_start,
            "end_monotonic_sec": now,
            "duration_sec": now - self.event_start,
            "samples": self.event_samples,
            "end_reason": reason,
        })
        self.active = False
        self.zero_since = None
        self.event_start = None
        self.event_samples = 0
        self.event_stream = None
        self.event_writer = None

