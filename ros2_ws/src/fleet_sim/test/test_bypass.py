"""One broken robot must not stop the factory: the others drive round it."""
import math
import os

import pytest

from fleet_sim import factory_map as fm
from fleet_sim.amr import AMRSim
from fleet_sim.route import gap_ahead, nearest, yaw_from_quat
from fleet_sim.tasks import TaskRunner

FACTORY = os.path.join(os.path.dirname(__file__), "..", "models", "factory_robot.xml")


def test_floor_check_knows_the_machines_and_walls():
    assert fm.floor_clear(0.0, -1.5)                    # open floor inside the lane
    assert not fm.floor_clear(0.0, 0.0)                 # conveyor
    assert not fm.floor_clear(4.9, 0.3)                 # CNC-2
    assert not fm.floor_clear(6.9, 0.0)                 # east wall
    assert fm.path_clear([(5.5, -1.0), (5.5, 1.0)])     # the gap between CNC-2 and the lane
    assert fm.near_lane(0.0, -2.2) and not fm.near_lane(-6.2, -4.0)   # dock is not lane


def test_plans_a_pass_on_the_inside_and_skips_the_blocked_node():
    r = TaskRunner()
    r.last_node, r.queue = "PACK-1", []
    r.assign("O1", "deliver", "packed order", "SHIP", "SHIP")
    broken = [(0.0, -2.2)]                              # broken down right on PACK-2
    r.command(-1.0, -2.2, 0.0, -1.0, 0.0, 90.0, broken, broken)
    assert len(r.detour) == 2
    assert all(y > -2.2 + 0.5 for _, y in r.detour)    # inside of the lane (the north side)
    assert "PACK-2" not in r.queue and r.queue[0] == "PACK-3"


def test_station_taken_by_a_broken_robot_is_served_from_behind_it():
    """Real physics: a robot broke down just before PACK-1; ours loads from behind it."""
    sim = AMRSim(FACTORY, peers=1)
    broken = (-3.9, -2.2)
    sim.set_peer(0, *broken, 0.0)
    sim.set_pose(-5.5, -2.2, 0.0)
    r = TaskRunner()
    r.last_node, r.queue = "DOCK-OUT", []
    r.assign("O1", "deliver", "packed order", "PACK-1", "SHIP")
    for _ in range(int(20 / 0.02)):
        (x, y, _), quat = sim.pose()
        yaw = yaw_from_quat(*quat)
        rng = nearest(sim.range_m(), gap_ahead(x, y, yaw, [broken]))
        sim.drive(*r.command(x, y, yaw, rng, sim.time, 90.0, [broken], [broken]))
        sim.step(0.02)
        if r.state != "to_pickup":
            break
    assert r.state == "loading"


def test_waits_behind_when_its_own_stop_is_taken():
    r = TaskRunner()
    r.last_node, r.queue = "PACK-1", []
    r.assign("O1", "deliver", "machined part", "PACK-2", "SHIP")
    broken = [(0.0, -2.2)]
    r.command(-1.0, -2.2, 0.0, -1.0, 0.0, 90.0, broken, broken)
    assert r.detour == []                               # loads from just behind it instead


@pytest.mark.parametrize("broken, start, after, job, passed_when", [
    # broken down on PACK-2 (south lane); ours carries a packed order to SHIP
    ((0.0, -2.2), (-2.5, -2.2, 0.0), "PACK-1", ("PACK-3", "SHIP"), lambda x, y: x > 0.8),
    # broken down on CNC-2, in the narrow gap beside the machine; ours goes to RACK-A
    ((6.2, 0.0), (6.2, -1.8, math.pi / 2), "SE", ("RACK-A", "RACK-A"), lambda x, y: y > 0.8),
    # broken down just round the SW corner; ours comes down the west side to PACK-3
    ((-5.41, -2.16), (-6.2, -0.5, -math.pi / 2), "CNC-1", ("PACK-3", "PACK-3"),
     lambda x, y: x > -4.5),
    # broken down just before the SE corner; ours has no job and keeps roaming round it
    ((5.86, -2.2), (3.0, -2.2, 0.0), "PACK-3", None, lambda x, y: y > 0.5),
])
def test_robot_drives_round_a_broken_robot_and_delivers(broken, start, after, job, passed_when):
    """Real physics: our robot passes the broken one and finishes its job."""
    sim = AMRSim(FACTORY, peers=1)
    sim.set_peer(0, *broken, 0.0)
    sim.set_pose(*start)
    r = TaskRunner()
    r.last_node, r.queue = after, []
    if job:
        r.assign("O1", "deliver", "part", *job)
    closest, passed = 9.0, False
    for _ in range(int(40 / 0.02)):
        (x, y, _), quat = sim.pose()
        yaw = yaw_from_quat(*quat)
        watch = [] if r.detour else [broken]           # as robot_node: passing, not queuing
        rng = nearest(sim.range_m(), gap_ahead(x, y, yaw, watch))
        sim.drive(*r.command(x, y, yaw, rng, sim.time, 90.0, [broken], [broken]))
        sim.step(0.02)
        closest = min(closest, math.dist((x, y), broken))
        passed = passed or passed_when(x, y)
        if (job and r.state == "idle") or (not job and passed):
            break
    assert passed and r.state == "idle" and (not job or r.last_node == job[1])
    assert closest > 0.5                                 # never touched it
