import math
import os

from fleet_sim import factory_map as fm
from fleet_sim.amr import AMRSim
from fleet_sim.dispatch import Dispatcher
from fleet_sim.route import yaw_from_quat
from fleet_sim.tasks import TaskRunner, merge_clear

FACTORY = os.path.join(os.path.dirname(__file__), "..", "models", "factory_robot.xml")


def test_lane_is_one_way_and_loops():
    assert fm.lane_path("NE", "RACK-B") == ["RACK-A", "RACK-B"]
    assert fm.lane_path("RACK-B", "RACK-A")[-1] == "RACK-A"       # the long way round
    assert fm.lane_distance("PACK-1", "PACK-2") == 3.5


def test_dock_paths_go_in_at_the_top_and_out_at_the_bottom():
    assert fm.dock_in_path("CNC-1", "PAD-2") == ["SW", "PAD-1", "PAD-2"]
    assert fm.dock_out_path("PAD-2") == ["DOCK-SW", "PAD-3", "DOCK-SE", "DOCK-HOLD", "DOCK-OUT"]


def test_free_pad_fills_deepest_first_and_never_blocks():
    assert fm.free_pad(set()) == "PAD-3"
    assert fm.free_pad({"PAD-3"}) == "PAD-2"
    assert fm.free_pad({"PAD-3", "PAD-2"}) == "PAD-1"
    assert fm.free_pad({"PAD-1"}) is None          # nobody can get past a busy PAD-1


def test_merge_waits_only_for_lane_traffic_coming_in():
    assert merge_clear([(-5.5, -2.2)]) is False     # coming along the lane
    assert merge_clear([(-3.0, -2.2)]) is True      # already gone past
    assert merge_clear([(-6.2, -3.1)]) is True      # charging on PAD-1


def test_dispatcher_gives_the_nearest_pickup_and_counts_deliveries():
    d = Dispatcher(seed=3, policy="v1")
    d.on_status("r1", "idle", "", False, "NE", 90.0, 0.0)
    (_rid, task), = d.tick(0.0)[0]
    others = [o.pickup for o in d.orders]
    assert all(fm.lane_distance("NE", task.pickup) <= fm.lane_distance("NE", p) for p in others)
    d.on_status("r1", "to_dropoff", task.task_id, True, task.pickup, 89.0, 10.0)
    logs = d.on_status("r1", "idle", task.task_id, False, task.dropoff, 88.0, 20.0)
    assert d.delivered == 1 and "delivered" in logs[0]


def test_dispatcher_sends_low_robots_to_charge_and_requeues_lost_jobs():
    d = Dispatcher(charge_below=50.0)
    d.on_status("r1", "idle", "", False, "NE", 30.0, 0.0)
    d.on_status("r2", "idle", "", False, "NE", 90.0, 0.0)
    sent = dict(d.tick(0.0)[0])
    assert sent["r1"].kind == "charge" and sent["r1"].dropoff == "PAD-3"
    lost_order = sent["r2"].task_id
    d.on_status("r1", "to_charger", sent["r1"].task_id, False, "SW", 30.0, 6.0)
    _, logs = d.tick(6.0)                          # r2 silent for 6 s
    assert any("r2 lost contact" in line for line in logs)
    assert d.orders[0].task_id == lost_order


def test_robot_delivers_a_part_in_the_factory():
    """Real physics: start before RACK-B, load there, unload at CNC-1."""
    runner = TaskRunner(start_fraction=0.0)
    runner.last_node, runner.queue = "NE", []
    sim = AMRSim(FACTORY)
    sim.set_pose(5.6, 2.2, math.pi)                # on the north lane, facing west
    runner.assign("O1", "deliver", "raw stock", "RACK-B", "CNC-1")
    seen = []
    for _ in range(int(60 / 0.02)):
        (x, y, _), quat = sim.pose()
        sim.drive(*runner.command(x, y, yaw_from_quat(*quat), sim.range_m(), sim.time, 90.0))
        sim.step(0.02)
        if not seen or seen[-1] != runner.state:
            seen.append(runner.state)
        if runner.state == "idle":
            break
    assert seen == ["to_pickup", "loading", "to_dropoff", "unloading", "idle"]
    assert not runner.carrying and runner.last_node == "CNC-1"


def test_conveyor_parts_ride_the_belt_and_loop():
    import pytest
    viewer = pytest.importorskip("fleet_sim.fleet_viewer")    # needs ROS sourced
    assert viewer.belt_x(-2.6, 4.0) == pytest.approx(-1.6)    # 0.25 m/s for 4 s
    assert viewer.belt_x(3.8, 2.0) == pytest.approx(-3.5)     # 0.4 m past the end: back at the start
