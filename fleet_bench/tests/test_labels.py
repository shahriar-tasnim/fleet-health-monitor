import json

from fleet_bench.labels import Incident, label_run, main
from fleet_bench.scenarios import Injection


def rows(t0, t1, waits, step=0.5, robots=("r1", "r2", "r3", "r4")):
    """Privileged rows for every robot every `step` s; waits = {robot: blocked_by}."""
    out, t = [], t0
    while t <= t1 + 1e-9:
        out += [{"t": round(t, 3), "robot": r, "blocked_by": waits.get(r, "")} for r in robots]
        t += step
    return out


def inj(robot="r1", t_on=10.0, t_off=40.0, sid="S4", label="single_robot_stop"):
    return Injection("i001", sid, label, "MOTOR_STALL", (robot,), t_on, t_off)


def test_injected_incident_gets_queue_and_drain_time():
    data = rows(0, 9, {}) + rows(10, 50, {"r2": "r1", "r3": "r2"}) + rows(50.5, 80, {})
    (i,) = label_run(data, [inj()])
    assert (i.label, i.root, i.source) == ("single_robot_stop", "r1", "injected")
    assert i.affected == ("r1", "r2", "r3")
    assert i.start == 10.0 and i.end == 50.0           # queue drained 10 s after removal


def test_drain_is_capped():
    data = rows(10, 400, {"r2": "r1"})
    (i,) = label_run(data, [inj()], drain_s=60)
    assert i.end == 100.0


def test_injection_with_no_queue_ends_at_removal():
    (i,) = label_run(rows(0, 80, {}), [inj()])
    assert i.end == 40.0 and i.affected == ("r1",)


def test_emergent_deadlock_ring():
    data = rows(0, 5, {}) + rows(5.5, 40, {"r1": "r2", "r2": "r1"}) + rows(40.5, 60, {})
    (i,) = label_run(data, [])
    assert (i.label, i.root, i.source) == ("deadlock", "", "emergent")
    assert i.affected == ("r1", "r2") and i.start == 5.5 and i.end == 40.0


def test_the_queue_behind_a_ring_is_affected_too():
    data = rows(0, 40, {"r1": "r2", "r2": "r1", "r3": "r2"}) + rows(40.5, 60, {})
    (i,) = label_run(data, [])
    assert i.label == "deadlock" and i.ring and i.affected == ("r1", "r2", "r3")


def test_emergent_congestion_needs_queue_and_hold():
    short = rows(0, 10, {"r2": "r1", "r3": "r2"}) + rows(10.5, 30, {})
    assert label_run(short, []) == []                  # 10 s < hold_s
    lone = rows(0, 60, {"r2": "r1"})
    assert label_run(lone, []) == []                   # queue of one
    long = rows(0, 25, {"r2": "r1", "r3": "r2"}) + rows(25.5, 50, {})
    (i,) = label_run(long, [])
    assert (i.label, i.root, i.affected) == ("congestion", "r1", ("r1", "r2", "r3"))


def test_a_queue_that_does_not_clear_is_an_incident_of_its_head():
    data = rows(0, 40, {"r2": "r1", "r3": "r2"}) + rows(40.5, 60, {})
    (i,) = label_run(data, [])
    assert (i.label, i.root, i.source) == ("single_robot_stop", "r1", "emergent")
    (i,) = label_run(data, [], jam_s=60.0)
    assert i.label == "congestion"


def test_queue_behind_injected_robot_is_not_also_congestion():
    data = rows(10, 60, {"r2": "r1", "r3": "r2", "r4": "r3"})
    out = label_run(data, [inj(t_off=60)])
    assert [i.source for i in out] == ["injected"]


def test_silent_robot_wait_goes_stale():
    data = rows(0, 30, {"r2": "r1", "r3": "r2"}, robots=("r1", "r3")) \
        + [{"t": 0.0, "robot": "r2", "blocked_by": "r1"}]
    assert label_run(data, []) == []                   # r2 silent, chain broken after 2 s


def test_cli_and_round_trip(tmp_path):
    priv, applied, out = tmp_path / "p.jsonl", tmp_path / "a.jsonl", tmp_path / "i.json"
    priv.write_text("\n".join(json.dumps(r) for r in rows(10, 50, {"r2": "r1"})))
    applied.write_text(json.dumps(inj().to_dict()))
    assert main(["--privileged", str(priv), "--injections", str(applied), "--out", str(out)]) == 0
    (i,) = [Incident.from_dict(d) for d in json.loads(out.read_text())]
    assert i.affected == ("r1", "r2")


def test_ring_through_injected_robot_belongs_to_the_injection():
    data = rows(10, 60, {"r1": "r2", "r2": "r1", "r3": "r2"})
    (i,) = label_run(data, [inj(sid="S2", label="deadlock", t_off=60)])
    assert i.ring and i.affected == ("r1", "r2", "r3") and i.source == "injected"


def test_wrong_way_that_met_nobody_is_a_single_robot_stop():
    (i,) = label_run(rows(10, 60, {"r2": "r1"}), [inj(sid="S2", label="deadlock")])
    assert not i.ring and i.label == "single_robot_stop" and i.sid == "S2"


def test_a_pair_injection_lists_both_robots_as_the_cause():
    pair = Injection("i002", "S3", "livelock", "YIELD_LOOP", ("r1", "r2"), 10.0, 40.0)
    (i,) = label_run(rows(0, 50, {}), [pair])
    assert (i.root, i.roots, i.causes) == ("", ("r1", "r2"), ("r1", "r2"))
