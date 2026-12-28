"""The telemetry-only reference detector, on hand-made telemetry."""
import json
import math

from fleet_bench.detector import Config, detect
from fleet_bench.vda import state_record

from fleet_bench import detector


def run(robots, seconds, hz=2.0, config=None):
    """robots: {id: f(t) -> dict(x, y, theta, v, estop, battery, charging) or None (silent)}."""
    recs, header = [], {}
    for k in range(int(seconds * hz)):
        t = k / hz
        for rid, f in robots.items():
            s = f(t)
            if s is None:
                continue
            v, th = s.get("v", 0.0), s.get("theta", 0.0)
            header[rid] = header.get(rid, -1) + 1
            recs.append(state_record(rid, t, header[rid], s["x"], s["y"], th, v * math.cos(th),
                                     v * math.sin(th), 0.0, s.get("battery", 80.0),
                                     v != 0.0, s.get("estop", False),
                                     charging=s.get("charging", False)))
    return detect(recs, config)


def parked(x, y, theta=0.0, **kw):
    return lambda t: dict(x=x, y=y, theta=theta, **kw)


def cruising(y, x0=0.0, v=0.3):
    """Drives east along y, wrapping every 20 m: normal traffic."""
    return lambda t: {"x": (x0 + v * t) % 20.0, "y": y, "theta": 0.0, "v": v}


def test_healthy_traffic_raises_nothing():
    alerts = run({f"r{i}": cruising(0.0, x0=2.0 * i) for i in range(5)}, 120)
    assert alerts == []


def test_a_robot_that_stops_for_no_visible_reason_is_a_single_robot_stop():
    alerts = run({"r1": lambda t: {"x": min(0.3 * t, 3.0), "y": 0.0, "v": 0.3 if t < 10 else 0.0},
                  "r2": cruising(5.0)}, 60)
    assert [(a["label"], a["root"]) for a in alerts] == [("single_robot_stop", "r1")]
    assert 25.0 <= alerts[0]["t"] <= 27.0                  # lone_stop_s after it stopped


def test_a_charging_robot_is_not_an_incident():
    assert run({"r1": parked(1.0, 0.0, charging=True), "r2": cruising(5.0)}, 60) == []


def test_a_robot_leaving_its_charger_is_not_an_incident():
    # Charges for 20 s, then stands still for 2 s more before it drives off.
    def charger(t):
        if t < 22:
            return {"x": 1.0, "y": 0.0, "charging": t < 20}
        return {"x": 1.0 + 0.3 * (t - 22), "y": 0.0, "v": 0.3}

    assert run({"r1": charger, "r2": cruising(5.0)}, 60) == []


def test_zone_estop_is_one_incident():
    alerts = run({"r1": lambda t: {"x": 0.0, "y": 0.0, "estop": t > 10},
                  "r2": lambda t: {"x": 2.0, "y": 0.0, "estop": t > 11},
                  "r3": lambda t: {"x": 4.0, "y": 0.0, "estop": t > 11}}, 60)
    assert [(a["label"], a["root"]) for a in alerts] == [("estop", "r1")]


def test_a_silent_robot_is_comms_loss_but_the_end_of_the_log_is_not():
    alerts = run({"r1": lambda t: None if 20 < t < 40 else cruising(0.0)(t),
                  "r2": cruising(3.0)}, 60)
    assert [(a["label"], a["root"]) for a in alerts] == [("comms_loss", "r1")]


def test_queue_behind_a_blocked_robot_is_one_incident_on_the_head():
    alerts = run({"head": parked(5.0, 0.0),
                  "q1": parked(4.2, 0.0),
                  "q2": parked(3.4, 0.0)}, 60)
    assert [(a["label"], a["root"]) for a in alerts] == [("single_robot_stop", "head")]
    assert alerts[0]["t"] >= Config().lone_stop_s


def test_giving_way_to_moving_traffic_is_not_an_incident():
    # Waits at an aisle exit, facing the loop, while loop robots keep going by in front.
    loop = {f"l{i}": cruising(0.0, x0=1.5 * i) for i in range(13)}
    alerts = run({**loop, "w": parked(6.0, -1.3, theta=math.pi / 2)}, 90)
    assert alerts == []


def test_head_on_deadlock_blames_the_robot_driving_the_wrong_way():
    def learner(x0):                    # normal traffic drives east along y=0, then moves away
        return lambda t: {"x": (x0 + 0.3 * t) % 14.0, "y": 0.0 if t < 40 else 10.0, "v": 0.3}

    def wrong(t):                       # appears at t=40, drives west against the flow
        if t < 40:
            return None
        x = max(6.4, 12.0 - 0.3 * (t - 40))
        return {"x": x, "y": 0.0, "theta": math.pi, "v": 0.3 if x > 6.4 else 0.0}

    def east(t):                        # normal traffic, until it meets the wrong-way robot
        if t < 40:
            return None
        x = min(5.6, 0.3 * (t - 40))
        return {"x": x, "y": 0.0, "theta": 0.0, "v": 0.3 if x < 5.6 else 0.0}

    alerts = run({"r1": wrong, "r2": east, **{f"f{i}": learner(2.0 * i) for i in range(4)}},
                 120)
    assert [(a["label"], a["root"]) for a in alerts] == [("deadlock", "r1")]


def test_livelock_is_moving_but_going_nowhere():
    def dither(t):
        phase = int(t / 1.5) % 2
        x = 3.0 + (0.2 * ((t % 1.5) / 1.5) if phase == 0 else 0.2 - 0.2 * ((t % 1.5) / 1.5))
        return {"x": x, "y": 0.0, "theta": 0.0, "v": 0.13 if phase == 0 else -0.13}

    alerts = run({"r1": dither, "r2": cruising(4.0)}, 60)
    assert [(a["label"], a["root"]) for a in alerts] == [("livelock", "r1")]


def test_sudden_battery_drop_is_a_single_fault():
    alerts = run({"r1": lambda t: {"x": (0.3 * t) % 20, "y": 0.0, "v": 0.3,
                                       "battery": 80.0 if t < 20 else 15.0}}, 40)
    assert [(a["label"], a["root"]) for a in alerts] == [("single_fault", "r1")]


def test_battery_going_low_is_raised_once_when_switched_on():
    alerts = run({"r1": lambda t: {"x": (0.3 * t) % 20, "y": 0.0, "v": 0.3,
                                   "battery": 30.0 - 0.5 * t}}, 60,
                 config=Config(battery_low_pct=20.0))
    assert [(a["label"], a["root"]) for a in alerts] == [("single_fault", "r1")]
    assert 20.0 <= alerts[0]["t"] <= 21.0


def test_cli_writes_alerts(tmp_path):
    tel = tmp_path / "telemetry.jsonl"
    with open(tel, "w") as f:
        f.writelines(json.dumps(state_record("r1", k / 2, k, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 80.0,
                                            True, False)) + "\n" for k in range(120))
    out = tmp_path / "alerts.jsonl"
    cfg = tmp_path / "cfg.json"
    cfg.write_text(json.dumps({"lone_stop_s": 2.0}))
    detector.main(["--telemetry", str(tel), "--out", str(out), "--config", str(cfg)])
    rows = [json.loads(line) for line in out.read_text().splitlines()]
    assert rows[0]["label"] == "single_robot_stop" and rows[0]["t"] < 5.0
