import csv
import importlib.util
from pathlib import Path


SOURCE = Path(__file__).resolve().parents[1] / "scripts" / "mode0_event_writer.py"
SPEC = importlib.util.spec_from_file_location("sim_mode0_event_writer", SOURCE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_sim_events_are_numbered_and_split_after_zero_settles(tmp_path):
    writer = MODULE.Mode0EventWriter(
        tmp_path, ["sample", "x_vel"], zero_settle_sec=0.5)
    writer.observe(0, 0.2, 1.0)
    writer.write({"sample": 1, "x_vel": 0.2})
    writer.observe(0, 0.0, 1.1)
    writer.observe(0, 0.1, 1.4)
    writer.write({"sample": 2, "x_vel": 0.1})
    writer.observe(0, 0.0, 2.0)
    writer.observe(0, 0.0, 2.5)
    writer.observe(0, -0.1, 3.0)
    writer.write({"sample": 3, "x_vel": -0.1})
    writer.close(3.2)

    assert [path.name for path in writer.event_files] == [
        "event_001.csv", "event_002.csv"]
    with writer.event_files[0].open(newline="", encoding="utf-8") as stream:
        assert [row["sample"] for row in csv.DictReader(stream)] == ["1", "2"]

