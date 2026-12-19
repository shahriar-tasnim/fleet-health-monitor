"""Baselines B1 to B5 on hand-made telemetry."""
import json
import math

import pytest
from fleet_bench.baselines import run_monitor
from fleet_bench.vda import state_record

from fleet_bench import baselines


def records(robots, seconds, hz=2.0):
    """robots: {id: f(t) -> {x, y, theta, v, driving, estop, battery, errors} or None}."""
    out, header = [], {}
    for k in range(int(seconds * hz)):
        t = k / hz
        for rid, f in robots.items():
            s = f(t)
            if s is None:
                continue
            v, th = s.get("v", 0.0), s.get("theta", 0.0)
            header[rid] = header.get(rid, -1) + 1
            out.append(state_record(rid, t, header[rid], s["x"], s["y"], th, v * math.cos(th),
                                    v * math.sin(th), 0.0, s.get("battery", 80.0),
                                    s.get("driving", v != 0.0), s.get("estop", False),
                                    s.get("errors", ())))
    return out


def cruising(y=0.0, x0=0.0, v=0.34, radius=3.0):
    """Drives round a circle (no jumps, unlike a wrapped straight line): normal traffic."""
    w = v / radius
    return lambda t: {"x": x0 * 10.0 + radius * math.cos(w * t), "y": y * 10.0 + radius *
                      math.sin(w * t), "theta": w * t + math.pi / 2, "v": v}


def stops_at(t_stop, y=3.0, v=0.34):
    """Drives east, then stands still from t_stop on."""
    return lambda t: {"x": v * min(t, t_stop), "y": y, "v": v if t < t_stop else 0.0}


def dither(t):
    phase = int(t / 1.5) % 2
    frac = (t % 1.5) / 1.5
    x = 3.0 + (0.2 * frac if phase == 0 else 0.2 - 0.2 * frac)
    return {"x": x, "y": 6.0, "v": 0.13 if phase == 0 else -0.13, "driving": True}


def labels(alerts):
    return [(a["robot"], a["label"]) for a in alerts]


@pytest.mark.parametrize("name", ["B1", "B2", "B3", "B5"])
def test_healthy_traffic_raises_nothing(name):
    recs = records({f"r{i}": cruising(x0=2.0 * i) for i in range(4)}, 200)
    assert run_monitor(name, recs) == []


@pytest.mark.parametrize("name", ["B1", "B2", "B3", "B5"])
def test_a_robot_that_stops_for_good_is_raised_once(name):
    recs = records({"r1": stops_at(40.0), "r2": cruising()}, 200)
    alerts = run_monitor(name, recs)
    assert labels(alerts) == [("r1", "")]
    assert alerts[0]["t"] > 40.0


def test_b1_timeout_is_a_parameter():
    recs = records({"r1": stops_at(40.0), "r2": cruising()}, 200)
    (fast,) = run_monitor("B1", recs, {"timeout_s": 10.0})
    (slow,) = run_monitor("B1", recs, {"timeout_s": 60.0})
    assert 50.0 <= fast["t"] <= 51.0 and 100.0 <= slow["t"] <= 101.0


def test_b1_misses_a_livelock_but_b2_sees_it():
    recs = records({"r1": dither, "r2": cruising()}, 120)
    assert run_monitor("B1", recs) == []
    assert labels(run_monitor("B2", recs)) == [("r1", "")]


def test_b3_reads_estop_errors_silence_and_battery():
    err = [{"errorType": "motor", "errorLevel": "FATAL"}]
    recs = records({
        "e": lambda t: {"x": 0.0, "y": 0.0, "estop": t > 10, "v": 0.0 if t > 10 else 0.34},
        "f": lambda t: {**cruising(y=2.0)(t), "errors": err if t > 20 else ()},
        "s": lambda t: None if 30 < t < 50 else cruising(y=4.0)(t),
        "b": lambda t: {**cruising(y=6.0)(t), "battery": 80.0 if t < 40 else 15.0},
    }, 60)
    got = labels(run_monitor("B3", recs))
    assert got == [("e", "estop"), ("f", "single_fault"), ("s", "comms_loss"),
                   ("b", "single_fault")]


def test_b4_flags_what_it_never_saw_in_training():
    pytest.importorskip("sklearn")
    healthy = {f"r{i}": cruising(y=2.0 * i, x0=1.0 * i) for i in range(4)}
    train = records(healthy, 300)
    test = records({**healthy, "r0": stops_at(60.0, y=0.0)}, 200)
    alerts = run_monitor("B4", test, train_records=train)
    assert ("r0", "") in labels(alerts)
    assert all(a["t"] > 60.0 for a in alerts if a["robot"] == "r0")


def test_b5_stall_gate_and_debounce():
    recs = records({"r1": stops_at(40.0), "r2": cruising()}, 120)
    (a,) = run_monitor("B5", recs)
    # stall gate needs 3 s of low rate, then 5 s of triggers to go to fault
    assert 43.0 <= a["t"] <= 52.0


def test_cli(tmp_path):
    tel = tmp_path / "telemetry.jsonl"
    tel.write_text("".join(json.dumps(r) + "\n"
                           for r in records({"r1": stops_at(5.0), "r2": cruising()}, 60)))
    out = tmp_path / "a.jsonl"
    baselines.main(["--monitor", "B1", "--param", "timeout_s=10", "--telemetry", str(tel),
                    "--out", str(out)])
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert rows and rows[0]["robot"] == "r1"
