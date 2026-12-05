import math
import os

from fleet_sim.amr import AMRSim
from fleet_sim.route import RouteFollower, yaw_from_quat

SQUARE = [(0, 0), (2, 0), (2, 2), (0, 2)]
FACTORY = os.path.join(os.path.dirname(__file__), "..", "models", "factory_robot.xml")


def test_drives_straight_when_on_heading():
    left, right = RouteFollower(SQUARE).command(0.5, 0.0, 0.0)
    assert left == right > 0


def test_turns_on_the_spot_when_facing_away():
    left, right = RouteFollower(SQUARE).command(0.5, 0.0, math.pi)
    assert left == -right


def test_advances_and_loops_waypoints():
    rf = RouteFollower(SQUARE)
    for point in [(2, 0), (2, 2), (0, 2), (0, 0)]:
        rf.command(*point, 0.0)
    assert rf.target == (2, 0)                  # wrapped around to the start


def test_waits_when_something_is_close_ahead():
    assert RouteFollower(SQUARE).command(0.5, 0.0, 0.0, range_m=0.2) == (0.0, 0.0)


def test_yaw_from_quaternion():
    yaw = 1.0
    assert abs(yaw_from_quat(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)) - yaw) < 1e-9


def test_robot_laps_the_factory_loop_without_getting_stuck():
    loop = [(-6.2, -2.2), (6.2, -2.2), (6.2, 2.2), (-6.2, 2.2)]
    sim = AMRSim(FACTORY)
    sim.set_pose(-6.2, -2.2, 0.0)
    rf = RouteFollower(loop)
    reached = 0
    last = rf.index
    while sim.time < 90:                        # one lap is about 80 s
        (x, y, _), q = sim.pose()
        sim.drive(*rf.command(x, y, yaw_from_quat(*q), sim.range_m()))
        sim.step(0.02)
        if rf.index != last:
            reached, last = reached + 1, rf.index
    assert reached >= 4                         # all four corners, so a full lap


def test_stops_for_a_robot_in_its_lane_only():
    from fleet_sim.route import gap_ahead
    assert 0 < gap_ahead(0, 0, 0.0, [(1.0, 0.1)]) < 0.6       # just ahead in our lane
    assert gap_ahead(0, 0, 0.0, [(-1.0, 0.0)]) == -1          # behind us
    assert gap_ahead(0, 0, 0.0, [(1.0, 1.2)]) == -1           # in the next lane over


def test_nearest_ignores_nothing_seen():
    from fleet_sim.route import nearest
    assert nearest(-1.0, 0.4) == 0.4 and nearest(-1.0, -1.0) == -1.0


def test_waits_instead_of_crawling():
    rf = RouteFollower(SQUARE)
    assert rf.command(0.5, 0.0, 0.0, range_m=0.37) == (0.0, 0.0)   # would be a stall-like crawl


def test_loop_from_spreads_robots_evenly():
    from fleet_sim.route import loop_from
    assert loop_from(SQUARE, 0.0) == SQUARE
    starts = [loop_from(SQUARE, i / 8)[0] for i in range(8)]   # perimeter 8 m: 1 m apart
    assert starts[1] == (1.0, 0.0) and starts[2] == (2, 0) and starts[5] == (1.0, 2.0)
    assert loop_from(SQUARE, 0.125)[1:] == [(2, 0), (2, 2), (0, 2), (0, 0)]
