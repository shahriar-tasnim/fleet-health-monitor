import json

from fleet_bench.vda import JsonlWriter, TelemetryTap, privileged_record, read_jsonl

VDA_KEYS = {"headerId", "timestamp", "version", "manufacturer", "serialNumber", "orderId",
            "lastNodeId", "nodeStates", "driving", "paused", "operatingMode", "agvPosition", "velocity",
            "batteryState", "errors", "safetyState"}


def test_no_record_before_first_pose():
    assert TelemetryTap().on_heartbeat("r1", 0.0, 90.0, False) is None


def test_state_record_is_vda_shaped_and_hides_traffic():
    tap = TelemetryTap()
    tap.on_pose("r1", 0.0, 1.0, 2.0, 0.0)
    tap.on_pose("r1", 0.5, 1.2, 2.0, 0.1)
    rec = tap.on_heartbeat("r1", 0.5, 88.0, True)
    assert set(rec) == VDA_KEYS
    assert "blocked_by" not in json.dumps(rec) and "route" not in json.dumps(rec)
    assert rec["velocity"]["vx"] == 0.4 and rec["velocity"]["omega"] == 0.2
    assert rec["safetyState"]["eStop"] == "MANUAL" and rec["driving"] is True
    assert rec["batteryState"]["batteryCharge"] == 88.0


def test_header_ids_count_per_robot():
    tap = TelemetryTap()
    for r in ("r1", "r2"):
        tap.on_pose(r, 0.0, 0.0, 0.0, 0.0)
    ids = [tap.on_heartbeat(r, 1.0, 50, False)["headerId"] for r in ("r1", "r1", "r2")]
    assert ids == [0, 1, 0]


def test_heading_wraps_round_pi():
    tap = TelemetryTap()
    tap.on_pose("r1", 0.0, 0.0, 0.0, 3.1)
    tap.on_pose("r1", 1.0, 0.0, 0.0, -3.1)
    omega = tap.on_heartbeat("r1", 1.0, 50, False)["velocity"]["omega"]
    assert 0.08 < omega < 0.09


def test_driving_means_really_moving_or_turning():
    tap = TelemetryTap()
    tap.on_pose("r1", 0.0, 1.0, 2.0, 0.0)
    tap.on_pose("r1", 0.5, 1.0, 2.0, 0.0)                   # stands still, whatever it was told
    assert tap.on_heartbeat("r1", 0.5, 88.0, False)["driving"] is False
    tap.on_pose("r1", 1.0, 1.0, 2.0, 0.3)                   # turns on the spot
    assert tap.on_heartbeat("r1", 1.0, 88.0, False)["driving"] is True
    tap.on_pose("r1", 1.5, 1.2, 2.0, 0.3)
    assert tap.on_heartbeat("r1", 1.5, 88.0, False)["driving"] is True


def test_order_progress_and_charging_are_filled_in():
    tap = TelemetryTap()
    tap.on_pose("r1", 0.0, 1.0, 2.0, 0.0)
    rec = tap.on_heartbeat("r1", 0.0, 50, False)            # before the first status
    assert (rec["orderId"], rec["nodeStates"], rec["batteryState"]["charging"]) == ("", [], False)
    tap.on_status("r1", "D7", "NE", ["A4-N", "T4"], False)
    rec = tap.on_heartbeat("r1", 0.5, 50, False)
    assert rec["orderId"] == "D7" and rec["lastNodeId"] == "NE"
    assert [n["nodeId"] for n in rec["nodeStates"]] == ["A4-N", "T4"]
    tap.on_status("r1", "C1", "PAD-1", [], True)
    assert tap.on_heartbeat("r1", 1.0, 50, False)["batteryState"]["charging"] is True


def test_writer_starts_a_new_file(tmp_path):
    for value in (1, 2):                                    # 1: an interrupted run
        w = JsonlWriter(tmp_path / "t.jsonl")
        w.write({"v": value})
        w.close()
    assert read_jsonl(tmp_path / "t.jsonl") == [{"v": 2}]


def test_jsonl_round_trip(tmp_path):
    path = tmp_path / "p.jsonl"
    w = JsonlWriter(path)
    w.write(privileged_record("r1", 1.0, "r2", 3.0, False, 1.0, 2.0))
    w.close()
    assert read_jsonl(path)[0]["blocked_by"] == "r2"
