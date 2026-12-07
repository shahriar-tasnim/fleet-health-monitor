"""factory_map.zone: which named place a floor position belongs to."""
import math

import pytest
from fleet_sim import factory_map as fm


@pytest.mark.parametrize("name", sorted(fm.STATIONS) + fm.PADS)
def test_at_a_station_or_pad(name):
    x, y = fm.POINTS[name]
    assert fm.zone(x, y) == name
    assert fm.zone(x + 0.3, y - 0.2) == name          # parked a little off the mark


def test_between_stations_is_the_lane_segment():
    assert fm.zone(1.5, -2.2) == "PACK-2 → PACK-3"    # half-way along the south wall
    assert fm.zone(1.5, -2.6) == "PACK-2 → PACK-3"    # pulled out a bit to pass someone
    assert fm.zone(6.2, 1.2) == "CNC-2 → NE"          # east side, driving north


def test_dock_and_open_floor():
    assert fm.zone(-4.8, -3.4) == fm.DOCK             # DOCK-HOLD, waiting to merge
    assert fm.zone(0.0, 0.0) == fm.FLOOR              # on the conveyor: nowhere a robot goes
    assert fm.zone(0.0, 4.5) == fm.FLOOR              # by the north wall, off the lane


def test_every_lane_point_has_a_known_zone():
    known = set(fm.zones())
    for k in range(200):
        x, y, _, _ = fm.lane_start(k / 200)
        assert fm.zone(x, y) in known
    assert fm.UNKNOWN in known and len(known) == len(fm.zones())   # no duplicates


def test_segments_follow_driving_order():
    names = [name for name, _, _ in fm.lane_segments()]
    assert names[0] == "SW → DOCK-OUT" and names[-1] == "CNC-1 → SW"
    assert len(names) == len(fm.LANE)
    for _, a, b in fm.lane_segments():
        assert math.dist(a, b) > 0


def test_any_layout_can_be_passed_in():
    """Zones follow the plan they are given, not just today's factory."""
    plan = {"lane": [("A", (0.0, 0.0)), ("B", (4.0, 0.0)), ("C", (4.0, 3.0))],
            "dock": [("A", (0.0, 0.0)), ("PAD-X", (0.0, -2.0))],
            "stops": [("PICK", (2.0, 0.0)), ("PAD-X", (0.0, -2.0))]}
    assert fm.zone(2.1, 0.1, plan) == "PICK"
    assert fm.zone(3.3, 0.0, plan) == "A → B"
    assert fm.zone(2.0, 1.5, plan) == "C → A"                    # the loop closes
    assert fm.zone(0.0, -1.0, plan) == fm.DOCK
    assert fm.zone(0.0, -2.1, plan) == "PAD-X"
    assert fm.zone(10.0, 10.0, plan) == fm.FLOOR
    assert fm.zones(plan) == ["PICK", "PAD-X", "A → B", "B → C", "C → A",
                              fm.DOCK, fm.FLOOR, fm.UNKNOWN]
