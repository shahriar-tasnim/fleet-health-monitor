import json

import pytest
from fleet_bench.scenarios import (
    CATALOGUE,
    LABELS,
    Injection,
    main,
    make_schedule,
    pick_nearest,
    pick_zone,
)

IDS = [f"r{i}" for i in range(1, 11)]


def test_catalogue_covers_s1_to_s9_with_known_labels():
    assert sorted(CATALOGUE) == [f"S{i}" for i in range(1, 10)]
    assert all(s.label in LABELS for s in CATALOGUE.values())
    assert {s for s, c in CATALOGUE.items() if not c.ready} == {"S1"}
    assert CATALOGUE["S3"].pick == 2 and CATALOGUE["S2"].fault == "WRONG_WAY"


def test_schedule_is_reproducible_and_seed_dependent():
    a = make_schedule(IDS, 7200, seed=3)
    assert a == make_schedule(IDS, 7200, seed=3)
    assert a != make_schedule(IDS, 7200, seed=4)


def test_schedule_respects_window_and_never_shares_a_robot():
    sched = make_schedule(IDS, 7200, seed=1, per_hour=20)
    assert all(120 <= i.t_on and i.t_off <= 7200 - 120 for i in sched)
    by_robot = {}
    for i in sched:
        for r in i.robots:
            for a, b in by_robot.get(r, []):
                assert i.t_off <= a or i.t_on >= b
            by_robot.setdefault(r, []).append((i.t_on, i.t_off))


def test_every_ready_scenario_appears_and_zone_ones_pick_robots_later():
    sched = make_schedule(IDS, 7200, seed=1, per_hour=12)
    assert {i.sid for i in sched} == {s for s, c in CATALOGUE.items() if c.ready}
    zone = [i for i in sched if i.sid == "S6"]
    assert zone and all(i.robots == () and i.zone_radius_m > 0 for i in zone)
    pair = [i for i in sched if i.sid == "S3"]
    assert pair and all(i.robots == () and i.pick == 2 for i in pair)


def test_schedule_rejects_bad_requests():
    with pytest.raises(ValueError):
        make_schedule(IDS, 7200, seed=1, scenarios=["S1"])
    with pytest.raises(ValueError):
        make_schedule(IDS, 200, seed=1)


def test_injection_dict_round_trip():
    i = make_schedule(IDS, 7200, seed=1)[0]
    assert Injection.from_dict(json.loads(json.dumps(i.to_dict()))) == i


def test_pick_zone():
    poses = {"r1": (0, 0), "r2": (1, 0), "r3": (5, 0), "r10": (0, 2)}
    assert pick_zone(poses, "r1", 2.5) == ("r1", "r2", "r10")
    assert pick_zone(poses, "r9", 2.5) == ()


def test_cli_writes_schedule(tmp_path):
    out = tmp_path / "s.json"
    assert main(["--robots", "5", "--minutes", "30", "--out", str(out)]) == 0
    data = json.loads(out.read_text())
    assert data["robots"] == ["r1", "r2", "r3", "r4", "r5"] and data["injections"]


def test_pick_nearest_needs_enough_neighbours():
    poses = {"r1": (0, 0), "r2": (1, 0), "r3": (1.5, 0), "r4": (9, 9)}
    assert pick_nearest(poses, "r1", 2, 2.0) == ("r1", "r2")
    assert pick_nearest(poses, "r1", 2, 2.0, exclude=("r2",)) == ("r1", "r3")
    assert pick_nearest(poses, "r4", 2, 2.0) == ()
    assert pick_nearest(poses, "r1", 2, 2.0, exclude=("r1",)) == ()
