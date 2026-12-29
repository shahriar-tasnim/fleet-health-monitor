"""The ablation variants, on hand-made telemetry: each one loses just its own part."""
import csv
import json
import math

from fleet_bench.ablation import VARIANTS, detect, run
from fleet_bench.detector import detect as full
from fleet_bench.vda import state_record


def tape(robots, seconds=60):
    """robots: {id: f(t) -> dict(x, y, theta, v, ...) or None}. Sorted records at 2 Hz."""
    out = []
    for k in range(seconds * 2):
        for rid in sorted(robots):
            s = robots[rid](k / 2)
            if s:
                th, v = s.get("theta", 0.0), s.get("v", 0.0)
                vx = v if abs(th) < 1.0 else -v
                out.append(state_record(rid, k / 2, k, s["x"], s["y"], th, vx, 0.0, 0.0,
                                        s.get("battery", 80.0), v != 0.0, s.get("estop", False),
                                        charging=False))
    return out


def stands(x, y=0.0, theta=0.0, **kw):
    return lambda t: dict(x=x, y=y, theta=theta, **kw)


def found(records, variant):
    return [(a["label"], a["root"]) for a in detect(records, variant)]


def head_on():
    """Traffic drives east; r9 comes west and meets r1 nose to nose, with r2 and r3 behind."""
    def east(x0):
        return lambda t: {"x": min(x0 + 0.3 * t, x0 + 6.0), "y": 0.0, "v": 0.3 if t < 20 else 0.0}
    def ahead(x0):
        return lambda t: {"x": x0 + 0.3 * t, "y": 0.0, "v": 0.3}
    return tape({"r5": ahead(4.0), "r6": ahead(5.0), "r7": ahead(6.0), "r1": east(0.0), "r2": east(-1.0), "r3": east(-2.0),
                 "r9": lambda t: {"x": max(12.8 - 0.3 * t, 6.8), "y": 0.0, "theta": 3.14159,
                                  "v": 0.3 if t < 20 else 0.0}})


def test_full_is_the_unchanged_detector():
    assert detect(head_on(), "full") == full(head_on())


def test_the_cycle_rule_finds_the_deadlock():
    assert ("deadlock", "r9") in found(head_on(), "full")
    assert all(label != "deadlock" for label, _ in found(head_on(), "no_cycle"))
    assert all(label != "deadlock" for label, _ in found(head_on(), "no_graph"))


def test_without_giving_way_a_robot_beside_traffic_raises_an_alert():
    r = tape({"r1": stands(0.0), "r2": lambda t: {
        "x": 1.5 * math.cos(0.2 * t), "y": 1.5 * math.sin(0.2 * t), "v": 0.3}})
    assert found(r, "full") == []
    assert found(r, "no_yield") == [("single_robot_stop", "r1")]


def test_without_grouping_a_zone_stop_raises_one_alert_per_robot():
    r = tape({"r1": stands(0.0, estop=True), "r2": stands(2.0, estop=True)})
    assert found(r, "full") == [("estop", "r1")]
    assert found(r, "no_grouping") == [("estop", "r1"), ("estop", "r2")]
    assert all(label != "estop" for label, _ in found(r, "no_direct"))


def test_a_robot_shaking_in_place_needs_the_livelock_rule():
    r = tape({"r1": lambda t: {"x": 0.15 * (int(t * 2) % 2), "y": 0.0, "v": 0.3}})
    assert found(r, "full") == [("livelock", "r1")]
    assert found(r, "no_livelock") == []


def test_without_the_hold_off_a_stop_that_comes_back_raises_again():
    def f(t):
        go = 30 <= t < 40
        return {"x": 0.3 * min(max(t - 30, 0), 10), "y": 0.0, "v": 0.3 if go else 0.0}
    r = tape({"r1": f}, 80)
    assert len(found(r, "full")) == 1
    assert len(found(r, "no_rearm")) == 2


def test_run_writes_one_row_per_variant(tmp_path):
    d = tmp_path / "runs" / "e1"
    d.mkdir(parents=True)
    (tmp_path / "plan.json").write_text(json.dumps({"runs": [
        {"id": "e1", "group": "g", "scenario": "none", "layout": "l", "robots": 4,
         "policy": "zones", "seed": 1, "train": False, "duration_s": 60.0}]}))
    (d / "incidents.json").write_text("[]")
    (d / "telemetry.jsonl").write_text("".join(json.dumps(r) + "\n" for r in head_on()))
    run(str(tmp_path))
    with open(tmp_path / "ablation.csv", encoding="utf-8") as f:
        assert [r["monitor"] for r in csv.DictReader(f)] == list(VARIANTS)
