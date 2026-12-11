"""The second traffic planner ("priority"): no merge zones, loop traffic has right of way.

It must still say who each waiting robot waits for, because the benchmark uses that
(blocked_by in the heartbeat) as ground truth for both planners.
"""
import math

import pytest
from fleet_sim import factory_map as fm
from fleet_sim.tasks import TaskRunner


@pytest.fixture
def layout():
    yield fm.use
    fm.use(fm.DEFAULT)


def test_junction_blocker_names_the_robot_coming_in():
    assert fm.merge_blocker({"r2": (-5.5, -2.2)}) == "r2"        # coming along the lane
    assert fm.merge_blocker({"r2": (-3.0, -2.2)}) is None        # already gone past
    assert fm.merge_blocker({"r2": (-6.2, -3.1)}) is None        # charging on PAD-1
    # Two coming: the one nearest the merge point goes by first, so that is who we wait for.
    assert fm.merge_blocker({"far": (-5.9, -2.2), "near": (-5.0, -2.2)}) == "near"


def test_junction_clear_still_works_on_bare_positions(layout):
    layout("narrow_aisle")
    assert not fm.junction_clear("T4", [(4.4, 2.2)])
    assert fm.junction_clear("T4", [(2.6, 2.2)])
    assert fm.junction_clear("T4", [])
    assert fm.junction_blocker("T4", {"r9": (4.4, 2.2)}) == "r9"


def _leaving_dock():
    runner = TaskRunner(robot_id="r1")
    runner.state, runner.last_node = "leaving_dock", "DOCK-SE"
    runner.queue = [fm.DOCK_HOLD, fm.DOCK_EXIT]
    x, y = fm.POINTS[fm.DOCK_HOLD]
    return runner, (x, y, math.pi / 2)                          # at the hold, facing north


def test_priority_rejoining_the_loop_names_who_we_wait_for():
    runner, (x, y, yaw) = _leaving_dock()
    named = {"r2": (-5.5, -2.2)}
    assert runner.command(x, y, yaw, 5.0, 0.0, 99.0, list(named.values()),
                          named=named) == (0.0, 0.0)
    assert runner.waiting_for == "r2"


def test_priority_goes_when_the_loop_is_clear_or_only_a_broken_robot_is_there():
    runner, (x, y, yaw) = _leaving_dock()
    named = {"r2": (-3.0, -2.2)}
    assert runner.command(x, y, yaw, 5.0, 0.0, 99.0, list(named.values()),
                          named=named) != (0.0, 0.0)
    assert runner.waiting_for == ""
    runner, (x, y, yaw) = _leaving_dock()
    named = {"r2": (-5.5, -2.2)}
    assert runner.command(x, y, yaw, 5.0, 0.0, 99.0, list(named.values()),
                          broken=[named["r2"]], broken_ids={"r2"}, named=named) != (0.0, 0.0)
    assert runner.waiting_for == ""


def test_priority_aisle_exit_waits_for_loop_traffic_and_names_it(layout):
    layout("narrow_aisle")
    runner = TaskRunner(robot_id="r1")
    runner.state, runner.last_node, runner.queue = "to_pickup", "A4-N", ["T4", "T3"]
    hx, hy = fm.exit_hold("A4-N", "T4")
    named = {"r5": (4.4, 2.2)}
    assert runner.command(hx, hy, math.pi / 2, 5.0, 0.0, 99.0, list(named.values()),
                          named=named) == (0.0, 0.0)
    assert runner.waiting_for == "r5"
    named = {"r5": (2.6, 2.2)}                                    # it has gone by
    assert runner.command(hx, hy, math.pi / 2, 5.0, 0.0, 99.0, list(named.values()),
                          named=named) != (0.0, 0.0)
    assert runner.waiting_for == "" and runner.cleared == "T4"


def test_without_names_the_old_zone_less_rules_are_unchanged():
    runner, (x, y, yaw) = _leaving_dock()
    assert runner.command(x, y, yaw, 5.0, 0.0, 99.0, [(-5.5, -2.2)]) == (0.0, 0.0)
    assert runner.waiting_for == ""                               # no ids: nobody to name
