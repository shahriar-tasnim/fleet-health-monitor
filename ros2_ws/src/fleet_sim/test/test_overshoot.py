"""The PACK-2 bug (r8): a robot passing a broken robot must never turn back against the lane.

What happened: r8 was taking a machined part to PACK-2 along the south lane. A robot had
broken down a little past PACK-2. r8 planned its pass on the inside, pulled out before
PACK-2, drove past it, and then turned round to drive back to PACK-2 against the one-way
lane. Facing oncoming robots it waited for ever, with no motor command, so no detector saw it.
"""
import math

from fleet_sim import factory_map as fm
from fleet_sim.amr import AMRSim
from fleet_sim.route import gap_ahead, nearest, yaw_from_quat
from fleet_sim.tasks import TaskRunner
from test_bypass import FACTORY

PACK2 = fm.POINTS["PACK-2"]                    # (0.0, -2.2), on the south lane (driving east)


def drive(sim, r, broken, seconds, until):
    """Real physics with one broken robot; returns the smallest |heading| seen (0 = east)."""
    worst = 0.0
    for _ in range(int(seconds / 0.02)):
        (x, y, _), quat = sim.pose()
        yaw = yaw_from_quat(*quat)
        if -2.6 < y < -1.4 and -2.0 < x < 3.0:  # on the south lane near PACK-2
            worst = max(worst, abs(yaw))
        watch = [] if r.detour else [broken]
        rng = nearest(sim.range_m(), gap_ahead(x, y, yaw, watch))
        sim.drive(*r.command(x, y, yaw, rng, sim.time, 90.0, [broken], [broken]))
        sim.step(0.02)
        if until(r):
            break
    return worst


def test_r8_stops_at_its_station_instead_of_passing_it_and_turning_back():
    """The r8 case: broken robot 1.3 m past PACK-2; r8 must unload at PACK-2 first."""
    broken = (PACK2[0] + 1.3, PACK2[1])
    sim = AMRSim(FACTORY, peers=1)
    sim.set_peer(0, *broken, 0.0)
    sim.set_pose(-2.0, -2.2, 0.0)
    r = TaskRunner()
    r.last_node, r.queue = "PACK-1", []
    r.assign("O8", "deliver", "machined part", "PACK-1", "PACK-2")
    r.state, r.carrying, r.queue = "to_dropoff", True, ["PACK-2"]
    worst = drive(sim, r, broken, 25, lambda r: r.state == "unloading")
    assert r.state == "unloading" and r.last_node == "PACK-2"
    assert worst < math.radians(100)            # never pointed back west along the lane


def test_r8_after_unloading_passes_the_broken_robot_and_goes_on():
    broken = (PACK2[0] + 1.3, PACK2[1])
    sim = AMRSim(FACTORY, peers=1)
    sim.set_peer(0, *broken, 0.0)
    sim.set_pose(*PACK2, 0.0)
    r = TaskRunner()
    r.last_node, r.queue = "PACK-2", []
    r.assign("O9", "deliver", "packed order", "SHIP", "SHIP")
    drive(sim, r, broken, 40, lambda r: r.state == "loading")
    assert r.state == "loading" and r.last_node == "SHIP"


def test_a_stop_passed_during_a_detour_is_reached_by_looping_round():
    """If a pass ever does carry a robot beyond its stop, it drives on round the loop."""
    r = TaskRunner()
    r.last_node, r.came_from = "PACK-1", "DOCK-OUT"
    r.state, r.dropoff, r.task_id, r.queue = "to_dropoff", "PACK-2", "O1", ["PACK-2"]
    r.detour = [(1.4, -2.2)]                    # the pass ends 1.4 m beyond PACK-2
    r.command(1.3, -2.2, 0.0, -1.0, 0.0, 90.0)  # reaches the end of the pass
    left, right = r.command(1.4, -2.2, 0.0, -1.0, 0.1, 90.0)
    assert r.queue[0] == "PACK-3" and r.queue[-1] == "PACK-2"     # loops round
    assert "SE" in r.queue and "NE" in r.queue and "SW" in r.queue
    assert left > 0 and right > 0                                 # drives on, east


def test_a_stop_just_behind_after_a_pass_counts_as_arrived():
    r = TaskRunner()
    r.last_node, r.came_from = "PACK-1", "DOCK-OUT"
    r.state, r.dropoff, r.task_id, r.queue = "to_dropoff", "PACK-2", "O1", ["PACK-2"]
    r.detour = [(0.4, -2.2)]                    # the pass ends 0.4 m beyond PACK-2
    r.command(0.4, -2.2, 0.0, -1.0, 0.0, 90.0)
    assert r.state == "unloading" and r.last_node == "PACK-2"


def test_lane_corners_passed_during_a_detour_are_skipped():
    r = TaskRunner()
    r.last_node, r.came_from = "PACK-3", "PACK-2"
    r.state, r.dropoff, r.task_id = "to_dropoff", "RACK-A", "O1"
    r.queue = ["SHIP", "SE", "CNC-2", "NE", "RACK-A"]
    r.detour = [(5.6, -2.2)]                    # passed SHIP (5.0) while going round someone
    r.command(5.6, -2.2, 0.0, -1.0, 0.0, 90.0)
    assert r.queue[0] == "SE"


def test_in_an_aisle_a_broken_robot_at_the_exit_means_turn_back(tmp_path):
    """narrow_aisle: r6 waits to leave aisle 4 at T4, where r3 has broken down. There is no
    room to pass in an aisle, so r6 turns round and leaves by the bottom end (B4)."""
    fm.use("narrow_aisle")
    try:
        r = TaskRunner(robot_id="r6")
        r.last_node, r.came_from = "A4-N", "A4-S"
        r.state, r.task_id, r.pickup, r.dropoff = "to_pickup", "O1", "RECV-1", "PACK-1"
        r.queue = fm.lane_path("A4-N", "RECV-1", "A4-S")
        assert r.queue[0] == "T4"
        broken = [(3.6, 2.15)]                        # r3, right at the aisle mouth
        r.command(3.25, 1.3, math.pi / 2, -1.0, 0.0, 90.0, broken, broken)
        assert r.queue[:3] == ["A4-N", "A4-S", "B4"] and r.queue[-1] == "RECV-1"
        assert "T4" not in r.queue
    finally:
        fm.use(fm.DEFAULT)


def test_in_an_aisle_with_the_stop_at_the_broken_robot_it_waits():
    fm.use("narrow_aisle")
    try:
        r = TaskRunner(robot_id="r6")
        r.last_node, r.came_from = "A4-S", "B4"
        r.state, r.task_id, r.pickup, r.dropoff = "to_pickup", "O1", "A4-N", "PACK-1"
        r.queue = ["A4-N"]
        broken = [(3.6, 0.8)]                         # broken down on our pick face
        r.command(3.95, -0.2, math.pi / 2, -1.0, 0.0, 90.0, broken, broken)
        assert r.queue == ["A4-N"]
    finally:
        fm.use(fm.DEFAULT)


def test_passes_on_the_outside_where_racks_line_the_inside():
    """narrow_aisle, live session: r4 broke down 0.2 m before the T4 aisle mouth; racks fill
    the inside of the north lane there, so r3 passes it on the outside (north)."""
    fm.use("narrow_aisle")
    try:
        r = TaskRunner(robot_id="r3")
        r.last_node, r.came_from = "RECV-1", "NE"
        r.assign("O1", "deliver", "picked tote", "A1-N", "PACK-1")
        broken = [(3.83, 2.21)]
        r.command(4.73, 2.22, math.pi, -1.0, 0.0, 90.0, broken, broken)
        assert len(r.detour) == 2 and all(py > 2.2 + 0.5 for _, py in r.detour)
        assert "T4" not in r.queue and r.queue[0] == "T3"
    finally:
        fm.use(fm.DEFAULT)


def test_a_turn_into_an_aisle_beside_a_broken_robot_goes_round_by_the_other_end():
    """narrow_aisle, live session: r2 broke down 0.4 m before the T4 aisle mouth; r6 was
    going into aisle 4 there. It passes r2 along the loop and comes into aisle 4 from B4."""
    fm.use("narrow_aisle")
    try:
        r = TaskRunner(robot_id="r6")
        r.last_node, r.came_from = "RECV-1", "NE"
        r.assign("O1", "deliver", "picked tote", "A4-S", "PACK-1")
        assert r.queue[:2] == ["T4", "A4-N"]
        broken = [(4.0, 2.2)]
        r.command(5.0, 2.2, math.pi, -1.0, 0.0, 90.0, broken, broken)
        assert len(r.detour) == 2
        assert r.queue[0] == "T3" and r.queue[-1] == "A4-S" and "B4" in r.queue
        assert all(math.dist(p, broken[0]) >= 0.55 for p in r.detour)
    finally:
        fm.use(fm.DEFAULT)
