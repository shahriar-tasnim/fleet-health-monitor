import json

import pytest
from fleet_bench.labels import Incident
from fleet_bench.score import Alert, alerts_from_health_events, load_alerts, main, match, score


def inc(iid, label, start, end, root, affected):
    return Incident(iid, label, start, end, root, tuple(affected), "injected")


INCIDENTS = [
    inc("i1", "single_fault", 100, 200, "r1", ["r1", "r2", "r3"]),
    inc("i2", "estop", 300, 350, "r5", ["r5"]),
    inc("e1", "congestion", 500, 540, "r7", ["r7", "r8"]),
]


def test_perfect_monitor():
    alerts = [Alert(105, "r1", "single_fault"), Alert(302, "r5", "estop")]
    s = score(INCIDENTS, alerts, robots=10, hours=1)
    assert s["recall"] == s["precision"] == s["f1"] == 1.0
    assert s["latency_median_s"] == 3.5 and s["false_alarms"] == 0
    assert s["classification_macro_f1"] == 1.0 and s["root_cause_accuracy"] == 1.0
    assert s["alerts_per_detected_incident"] == 1.0


def test_per_robot_cascade_is_penalised_on_alert_quality():
    alerts = [Alert(120, "r2"), Alert(121, "r3"), Alert(125, "r1", "single_fault")]
    s = score(INCIDENTS, alerts, robots=10, hours=1)
    assert s["recall"] == 0.5 and s["alerts_per_detected_incident"] == 3.0
    assert s["root_cause_accuracy"] == 0.0             # first alert blamed r2
    assert s["classification_f1_by_class"]["single_fault"] == 0.0


def test_congestion_alerts_and_strays_are_false_alarms():
    alerts = [Alert(510, "r8"), Alert(900, "r4")]
    s = score(INCIDENTS, alerts, robots=4, hours=2)
    assert s["false_alarms"] == 2 and s["false_alarms_per_robot_hour"] == 0.25
    assert s["precision"] == 0.0 and s["recall"] == 0.0 and s["f1"] == 0.0


def test_grace_and_overlap_go_to_latest_started_incident():
    incs = [inc("a", "single_fault", 0, 100, "r1", ["r1", "r2"]),
            inc("b", "estop", 50, 60, "r2", ["r2"])]
    by, un = match(incs, [Alert(55, "r2"), Alert(65, "r2"), Alert(75, "r9")], grace_s=10)
    assert [a.t for a in by["b"]] == [55, 65] and by["a"] == [] and len(un) == 1


def test_flood_peak_uses_a_sliding_10_minute_window():
    alerts = [Alert(t, "r1") for t in (0, 100, 599, 650, 1300)]
    assert score([], alerts, 1, 1)["peak_alerts_per_10min"] == 3


def test_empty_inputs():
    s = score([], [], 10, 1)
    assert s["recall"] is None and s["precision"] is None and s["latency_median_s"] is None


def test_v2_health_events_become_alerts():
    rows = [
        {"robot": "r1", "fault": "MOTOR_STALL", "detail": "raised", "stamp": 5.0},
        {"robot": "r1", "fault": "MOTOR_STALL", "detail": "cleared", "stamp": 9.0},
        {"robot": "r2", "fault": "JAM", "detail": "raised", "stamp": 7.0},
        {"robot": "r3", "fault": None, "detail": "state change", "stamp": 8.0},
    ]
    assert alerts_from_health_events(rows) == [Alert(5.0, "r1", "single_robot_stop"),
                                               Alert(7.0, "r2", "")]


@pytest.mark.parametrize("kind", ["alerts", "events"])
def test_cli(tmp_path, kind):
    i, a, out = tmp_path / "i.json", tmp_path / "a.jsonl", tmp_path / "r.json"
    i.write_text(json.dumps([x.to_dict() for x in INCIDENTS]))
    row = ({"t": 110, "robot": "r1", "label": "single_fault"} if kind == "alerts"
           else {"robot": "r1", "fault": "MOTOR_STALL", "detail": "raised", "stamp": 110})
    a.write_text(json.dumps(row) + "\n")
    assert load_alerts(a)[0].robot == "r1"
    assert main(["--incidents", str(i), "--alerts", str(a), "--robots", "10", "--hours", "1",
                 "--json", str(out)]) == 0
    assert json.loads(out.read_text())["detected"] == 1


def test_blaming_any_robot_at_the_cause_is_right():
    pair = Incident("i9", "livelock", 100, 200, "", ("r1", "r2", "r3"), "injected",
                    roots=("r1", "r2"))
    s = score([pair], [Alert(110, "r2", "livelock")], robots=10, hours=1)
    assert s["root_cause_accuracy"] == 1.0
    s = score([pair], [Alert(110, "r3", "livelock")], robots=10, hours=1)
    assert s["root_cause_accuracy"] == 0.0
    assert Incident.from_dict(json.loads(json.dumps(pair.to_dict()))) == pair
