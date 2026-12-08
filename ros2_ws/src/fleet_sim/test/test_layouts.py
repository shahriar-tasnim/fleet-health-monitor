"""Warehouse layouts (fleet_sim/layouts/*.yaml): every one loads and is drivable, and the
routing rules hold on them: shortest drive, no dock shortcuts, no U-turns, keep left in
aisles, yield to the loop when leaving an aisle."""
import copy
import itertools

import pytest
from fleet_sim import factory_map as fm


@pytest.fixture
def layout():
    """Switch the active layout for one test, and back to the default afterwards."""
    yield fm.use
    fm.use(fm.DEFAULT)


def test_the_three_layouts_are_available_default_first():
    assert fm.available()[0] == "factory_loop"
    assert {"factory_loop", "narrow_aisle", "cross_dock"} <= set(fm.available())


@pytest.mark.parametrize("name", fm.available())
def test_every_layout_validates(name):
    spec = fm.load(name)                         # load() raises if validate() finds problems
    assert fm.validate(spec) == []
    assert spec["title"] and spec["flows"]


@pytest.mark.parametrize("name", fm.available())
def test_every_station_and_pad_is_reachable_from_every_loop_node_and_back(name, layout):
    layout(name)
    for start, _ in fm.LANE:
        for target in fm.STATION_LIST + fm.PADS:
            there = fm.route(start, target) if start != target else []
            assert not there or there[-1] == target
            back = fm.route(target, start) if start != target else []
            assert not back or back[-1] == start


@pytest.mark.parametrize("name", fm.available())
def test_the_dock_is_never_a_shortcut(name, layout):
    layout(name)
    for a, b in itertools.permutations(fm.STATION_LIST, 2):
        assert not set(fm.route(a, b)) & fm.DOCK_NODES, (a, b)


def test_a_station_off_the_graph_fails_validation():
    spec = copy.deepcopy(fm.load("narrow_aisle"))
    spec["nodes"]["LOST"] = [0.0, 0.0]
    spec["stations"].append("LOST")
    assert any("LOST cannot be reached" in p for p in fm.validate(spec))


def test_unknown_names_and_bad_aisles_fail_validation():
    spec = copy.deepcopy(fm.load("cross_dock"))
    spec["flows"][0]["to"].append("NOWHERE")
    assert fm.validate(spec) == ["unknown nodes ['NOWHERE']"]
    spec = copy.deepcopy(fm.load("cross_dock"))
    spec["aisles"].append(["SORT-1", "SORT-3"])
    assert any("must start and end on the loop" in p for p in fm.validate(spec))
    with pytest.raises(fm.LayoutError, match="unknown layout"):
        fm.load("no_such_layout")


def test_factory_loop_is_still_the_original_factory():
    plan = fm.layout("factory_loop")
    assert plan["aisles"] == []
    assert plan["lane"][0] == ("SW", (-6.2, -2.2))
    assert [n for n, _ in plan["stops"]][:4] == ["PACK-1", "PACK-2", "PACK-3", "SHIP"]
    assert fm.load("factory_loop")["scene"] == "factory.xml"     # the hand-made scene


def test_shortest_route_goes_through_an_aisle(layout):
    layout("narrow_aisle")
    assert fm.route("RECV-1", "A4-N") == ["T4", "A4-N"]
    assert fm.route("A4-N", "SHIP") == ["A4-S", "B4", "SHIP"]


def test_no_u_turn_back_the_way_we_came(layout):
    layout("narrow_aisle")
    # Came north up aisle 4 to A4-N: going on to SHIP means out at the top and round,
    # not turning back down the aisle into oncoming robots.
    path = fm.route("A4-N", "SHIP", came_from="A4-S")
    assert path[0] == "T4" and path[-1] == "SHIP"
    assert fm.roam_path("A4-N", came_from="A4-S") == ["T4"]
    assert fm.roam_path("RECV-1") == ["T4"]                        # on the loop: next node


def test_robots_keep_left_in_aisles_and_follow_the_centre_on_the_loop(layout):
    layout("narrow_aisle")
    k = fm.KEEP_LEFT_M
    assert fm.target_point("T4", "A4-N") == pytest.approx((3.6 + k, 0.8))   # southbound: east
    assert fm.target_point("A4-S", "A4-N") == pytest.approx((3.6 - k, 0.8))  # northbound: west
    assert fm.target_point("NE", "RECV-1") == fm.POINTS["RECV-1"]


def test_leaving_an_aisle_waits_for_loop_traffic(layout):
    layout("narrow_aisle")
    assert fm.exit_hold("A4-N", "T4") == pytest.approx((3.6 - fm.KEEP_LEFT_M,
                                                        2.2 - fm.EXIT_HOLD_M))
    assert fm.exit_hold("T4", "T3") is None and fm.exit_hold("T4", "A4-N") is None
    # The north lane runs west: a robot east of T4 is coming, one west of it has gone by.
    assert not fm.junction_clear("T4", [(4.4, 2.2)])
    assert fm.junction_clear("T4", [(2.6, 2.2)])
    assert fm.junction_clear("T4", [(3.25, 1.2), (3.95, 0.5)])     # in the aisle: not loop traffic


def test_pads_fill_deepest_first_and_never_past_a_busy_one(layout):
    layout("narrow_aisle")
    assert fm.free_pad(set()) == "PAD-3"
    assert fm.free_pad({"PAD-3"}) == "PAD-2"
    assert fm.free_pad({"PAD-2"}) == "PAD-1"                       # PAD-3 is behind PAD-2
    assert fm.free_pad({"PAD-1"}) is None                          # PAD-1 blocks the way in


def test_cross_dock_merge_looks_up_the_west_side(layout):
    layout("cross_dock")
    assert fm.DOCK_EXIT == "DOCK-OUT"
    assert not fm.merge_clear([(-5.6, -1.0)])                       # coming down towards it
    assert fm.merge_clear([(-5.6, -2.8)])                           # already past


@pytest.mark.parametrize("name", fm.available())
def test_robots_start_spread_round_the_loop(name, layout):
    layout(name)
    starts = [fm.lane_start(i / 10) for i in range(10)]
    for (ax, ay, _, _), (bx, by, _, _) in itertools.combinations(starts, 2):
        assert (ax - bx) ** 2 + (ay - by) ** 2 > 0.8 ** 2
    assert all(prev in fm.LANE_INDEX for *_, prev in starts)


def test_zones_include_aisles():
    plan = fm.layout("narrow_aisle")
    assert "A4-N ↔ A4-S" in fm.zones(plan)
    assert fm.zone(3.6, 0.0, plan) == "A4-N ↔ A4-S"
    assert fm.zone(5.0, 2.2, plan) == "RECV-1"
