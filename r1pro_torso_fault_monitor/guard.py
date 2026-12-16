"""Decode hdas_msg/FeedbackStatus for one lifetime of an external program."""

from copy import deepcopy
import math
import time


class TorsoFaultGuard:
    """Call update() for every torso frame. A stop stays set for this instance."""

    def __init__(self, timeout_sec=3.0):
        self.timeout_sec = float(timeout_sec)
        if not math.isfinite(self.timeout_sec) or self.timeout_sec <= 0:
            raise ValueError("timeout_sec must be finite and positive")
        self._received_at = None
        self._first_fault = None
        self._current = {"state": "WAITING", "stamp": None, "name_id": None, "errors": []}

    @property
    def stop_requested(self) -> bool:
        return self._first_fault is not None

    def update(self, msg, *, now=None) -> bool:
        """Return the latched stop request, including on the very first bad frame."""
        received_at = time.monotonic() if now is None else now
        stamp = {"sec": msg.header.stamp.sec, "nanosec": msg.header.stamp.nanosec}
        errors = [{"name": e.name, "error_code": int(e.error_code),
                   "error_description": list(e.error_description)} for e in msg.errors]
        faults = [entry for entry in errors if entry["error_code"] != 0]
        if faults:
            if self._first_fault is None:
                self._first_fault = {"stamp": stamp, "name_id": msg.name_id, "errors": faults}
            state = "FAULT"
        elif (len(errors) == 4 and
              {entry["name"] for entry in errors} == {"w1", "w2", "w3", "w4"}):
            state = "OK"
        else:
            state = "INCOMPLETE"
        self._current = {"state": state, "stamp": stamp, "name_id": msg.name_id, "errors": errors}
        self._received_at = received_at
        return self.stop_requested

    def status(self, *, now=None) -> dict:
        """Report reception freshness separately from the hardware fault latch."""
        report = deepcopy(self._current)
        age = None
        if self._received_at is not None:
            age = (time.monotonic() if now is None else now) - self._received_at
            if age >= self.timeout_sec:
                report["state"] = "STALE"
        report.update(age_sec=age, stop_requested=self.stop_requested,
                      first_fault=deepcopy(self._first_fault))
        return report
