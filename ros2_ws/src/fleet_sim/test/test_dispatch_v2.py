"""V2 dispatch: fleet-wide matching, rush orders, battery checks and charge scheduling."""
from collections import deque

import pytest
from fleet_sim import benchmark
from fleet_sim import factory_map as fm
from fleet_sim.dispatch import RESERVE_PCT, Dispatcher, Task


@pytest.fixture(autouse=True)
def factory():
    fm.use("factory_loop")
    yield
    fm.use("factory_loop")


def order(tid, pickup, dropoff="CNC-1", priority="normal", created=0.0):
    return Task(tid, "deliver", "raw stock", pickup, dropoff, created=created, priority=priority)


def idle(d, rid, node, battery=90.0, now=0.0):
    d.on_status(rid, "idle", "", False, node, battery, now)


def test_unknown_policy_is_refused():
    with pytest.raises(ValueError):
        Dispatcher(policy="v3")


def test_v2_gives_the_nearest_order_when_nothing_else_differs():
    d = Dispatcher(rush_share=0.0)
    idle(d, "r1", "NE")
    d.orders = deque([order("O1", "RACK-D"), order("O2", "RACK-A"), order("O3", "RACK-C")])
    (rid, task), = d.tick(0.0)[0]
    assert (rid, task.task_id) == ("r1", "O2")


def test_rush_order_beats_a_slightly_nearer_normal_one():
    d = Dispatcher(rush_share=0.0)
    idle(d, "r1", "NE")
    d.orders = deque([order("O1", "RACK-A"), order("O2", "RACK-B", priority="rush")])
    (_, task), = d.tick(0.0)[0]
    assert task.task_id == "O2"                    # RACK-B is 3 m further, the bonus is 15 m


def test_orders_are_matched_fleet_wide_not_robot_by_robot():
    # r1 is checked first by id. Robot-by-robot it would grab RACK-A (its nearest) and leave
    # r2, which sits right before RACK-A, the far order. Fleet-wide, r2 gets RACK-A.
    d = Dispatcher(rush_share=0.0)
    idle(d, "r1", "CNC-2")
    idle(d, "r2", "NE")
    d.orders = deque([order("O1", "RACK-A"), order("O2", "RACK-B")])
    sent = {rid: t.task_id for rid, t in d.tick(0.0)[0]}
    assert sent == {"r2": "O1", "r1": "O2"}


def test_busy_station_penalty_spreads_robots_out():
    d = Dispatcher(rush_share=0.0)
    idle(d, "r1", "NE")
    d.orders = deque([order("O1", "RACK-A"), order("O2", "RACK-A"), order("O3", "RACK-B")])
    d.tick(0.0)
    idle(d, "r2", "NE")
    (_, task), = [s for s in d.tick(0.5)[0] if s[0] == "r2"]
    assert task.pickup == "RACK-A"                 # 3 m penalty vs 3 m further: a tie goes A
    d.orders = deque([order("O4", "RACK-A"), order("O5", "RACK-B")])
    idle(d, "r3", "NE")
    (_, task), = [s for s in d.tick(1.0)[0] if s[0] == "r3"]
    assert task.pickup == "RACK-B"                 # two already heading to RACK-A


def test_never_plans_a_job_below_the_reserve():
    d = Dispatcher(rush_share=0.0)
    idle(d, "r1", "NE", battery=45.0)
    r = d.robots["r1"]
    near, far = order("O1", "RACK-A", "RACK-C"), order("O2", "RACK-A", "PACK-3")
    r.drain = 0.5                                  # a thirsty robot
    assert d.need_pct(r, near) < d.need_pct(r, far)
    for o in (near, far):
        assert d._safe(r, o) == (r.battery - d.need_pct(r, o) >= RESERVE_PCT)


def test_robot_with_no_safe_job_goes_to_charge():
    d = Dispatcher(rush_share=0.0)
    idle(d, "r1", "NE", battery=45.0)
    d.robots["r1"].drain = 1.0                     # every job would drain it below the reserve
    d.orders = deque([order("O1", "RACK-A", "PACK-3")])
    (_, task), = d.tick(0.0)[0]
    assert task.kind == "charge"


def test_only_the_lowest_robot_tops_up_early():
    d = Dispatcher(rush_share=0.0)
    idle(d, "r1", "NE", battery=60.0)
    idle(d, "r2", "NE", battery=55.0)
    idle(d, "r3", "NE", battery=90.0)
    sent = {rid: t.kind for rid, t in d.tick(0.0)[0]}
    assert sent["r2"] == "charge"
    assert sent["r1"] == "deliver" and sent["r3"] == "deliver"


def test_below_the_floor_every_robot_charges_while_pads_are_free():
    d = Dispatcher(rush_share=0.0)
    for i in range(4):
        idle(d, f"r{i + 1}", "NE", battery=30.0)
    kinds = [t.kind for _, t in d.tick(0.0)[0]]
    assert kinds.count("charge") == len(fm.PADS)   # one per pad, the rest wait


def test_drain_rate_is_learned_while_driving():
    d = Dispatcher()
    d.on_status("r1", "to_pickup", "O1", False, "NE", 80.0, 0.0)
    d.on_status("r1", "to_pickup", "O1", False, "RACK-A", 79.0, 5.0)    # 0.2 %/s
    assert d.robots["r1"].drain == pytest.approx(0.1 + 0.2 * (0.2 - 0.1))
    d.on_status("r1", "to_pickup", "O1", False, "RACK-A", 60.0, 6.0)    # a fault jump: ignored
    assert d.robots["r1"].drain == pytest.approx(0.12)
    assert d.forecast("r1", 100) == pytest.approx(60.0 - 12.0)


def test_rush_orders_are_made_and_lead_times_recorded():
    d = Dispatcher(seed=1, rush_share=1.0)
    idle(d, "r1", "NE")
    (_, task), = d.tick(0.0)[0]
    assert task.priority == "rush"
    d.on_status("r1", "to_dropoff", task.task_id, True, task.pickup, 89.0, 10.0)
    d.on_status("r1", "idle", task.task_id, False, task.dropoff, 88.0, 30.0)
    assert d.lead_times == [30.0] and d.rush_lead_times == [30.0]


@pytest.mark.parametrize("layout", fm.available())
def test_benchmark_runs_and_v2_keeps_every_robot_alive(layout):
    v1 = benchmark.run(layout, "v1", robots=6, minutes=8, seed=1)
    v2 = benchmark.run(layout, "v2", robots=6, minutes=8, seed=1)
    assert v1["delivered"] > 0 and v2["delivered"] > 0
    assert v2["dead_robots"] == 0 and v2["min_battery_pct"] > 15.0
