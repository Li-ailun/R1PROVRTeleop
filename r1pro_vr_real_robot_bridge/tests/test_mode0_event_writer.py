import csv

from r1pro_real_bridge.mode0_event_writer import Mode0EventWriter


def test_events_are_numbered_and_split_after_zero_settles(tmp_path):
    writer = Mode0EventWriter(
        tmp_path, ["sample", "x_vel"], zero_settle_sec=0.5)

    writer.observe(0, 0.2, 10.0)
    writer.write({"sample": 1, "x_vel": 0.2})
    writer.observe(0, 0.0, 10.1)
    writer.observe(0, 0.1, 10.4)
    writer.write({"sample": 2, "x_vel": 0.1})
    writer.observe(0, 0.0, 11.0)
    writer.observe(0, 0.0, 11.5)

    writer.observe(0, -0.2, 12.0)
    writer.write({"sample": 3, "x_vel": -0.2})
    writer.close(12.2)

    assert [path.name for path in writer.event_files] == [
        "event_001.csv", "event_002.csv"]
    with writer.event_files[0].open(newline="", encoding="utf-8") as stream:
        assert [row["sample"] for row in csv.DictReader(stream)] == ["1", "2"]
    with writer.event_files[1].open(newline="", encoding="utf-8") as stream:
        assert [row["sample"] for row in csv.DictReader(stream)] == ["3"]


def test_nonzero_x_outside_mode_zero_does_not_start_event(tmp_path):
    writer = Mode0EventWriter(tmp_path, ["sample"], zero_settle_sec=0.5)

    writer.observe(2, 1.0, 1.0)
    writer.write({"sample": 1})
    writer.close(2.0)

    assert writer.event_files == []


def test_leaving_mode_zero_closes_active_event(tmp_path):
    writer = Mode0EventWriter(tmp_path, ["sample"], zero_settle_sec=0.5)
    writer.observe(0, 0.1, 1.0)
    writer.write({"sample": 1})

    writer.observe(2, 0.1, 1.2)

    assert not writer.active
    with (tmp_path / "events.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert rows[0]["end_reason"] == "mode_exit"
