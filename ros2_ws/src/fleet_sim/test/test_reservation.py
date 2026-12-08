"""Merge points are one robot at a time (fleet_sim.reservation), and a scripted merge
conflict clears without an operator."""
import itertools
import math
import os

import pytest
from fleet_sim import factory_map as fm
from fleet_sim import reservation as rs
from fleet_sim.amr import AMRSim
from fleet_sim.route import gap_ahead, nearest, yaw_from_quat
from fleet_sim.scene import write_scene
from fleet_sim.tasks import TaskRunner

MODELS = os.path.join(os.path.dirname(__file__), "..", "models")


@pytest.fixture
def layout():
    yield fm.use
    fm.use(fm.DEFAULT)


# ---- which nodes are zones ------------------------------------------------------------------
def test_zones_are_the_dock_exit_and_the_aisle_mouths(layout):
    assert set(rs.zone_nodes(fm.load("factory_loop"))) == {"DOCK-OUT"}
    assert set(rs.zone_nodes(fm.load("narrow_aisle"))) == \
        {"DOCK-OUT", "T1", "T2", "T3", "T4", "B1", "B2", "B3", "B4"}
    assert set(rs.zone_nodes(fm.load("cross_dock"))) == {"DOCK-OUT", "T1", "B1", "T2", "B2"}


def test_a_layout_can_add_its_own_zones(layout):
    spec = dict(fm.load("factory_loop"), reserve=["CNC-2"])
    assert set(rs.zone_nodes(spec)) == {"DOCK-OUT", "CNC-2"}


@pytest.mark.parametrize("name", fm.available())
def test_zones_never_overlap_and_holds_are_outside_them(name):
    spec = fm.load(name)
    zones = rs.zone_nodes(spec)
    for a, b in itertools.combinations(zones.values(), 2):
        assert math.dist(a, b) > 2 * rs.ZONE_RADIUS_M
    hold = spec["nodes"][spec["dock_hold"]]
    assert math.dist(hold, zones[spec["dock"][-1]]) > rs.ZONE_RADIUS_M + 0.15


# ---- claims ---------------------------------------------------------------------------------
ZONES = {"Z": (0.0, 0.0)}


def claim(rid, x, y, upcoming=("Z",), now=0.0):
    c = rs.Claim(rid, ZONES)
    c.update(x, y, upcoming, now)
    return c


def test_a_zone_is_claimed_only_when_close_and_on_the_way():
    assert claim("r1", 1.5, 0.0).zone == "Z"
    assert claim("r1", 2.5, 0.0).zone == ""                        # too far yet
    assert claim("r1", 1.5, 0.0, upcoming=("A", "B")).zone == ""   # not going through it


def test_first_come_first_served_and_the_later_robot_waits_at_the_edge():
    early = claim("r5", -1.5, 0.0, now=10.0)
    late = claim("r2", 0.0, 0.85, now=10.4)
    peers = {"r5": (-1.5, 0.0), "r2": (0.0, 0.85)}
    claims = {"r5": ("Z", 10.0), "r2": ("Z", 10.4)}
    assert late.must_wait(0.0, 0.85, peers, claims) and late.waiting_for == "r5"
    assert not early.must_wait(-0.85, 0.0, peers, claims)          # its turn: drives in


def test_a_robot_inside_keeps_others_out_and_ties_go_to_the_lower_id():
    c = claim("r3", 0.8, 0.0, now=5.0)
    assert c.must_wait(0.8, 0.0, {"r9": (0.1, 0.1)}, {})           # r9 is in it
    assert rs.holder("Z", (0, 0), {}, {"r10": ("Z", 5.0)}, (), "r2", 5.0) == ""
    assert rs.holder("Z", (0, 0), {}, {"r2": ("Z", 5.0)}, (), "r10", 5.0) == "r2"


def test_broken_robots_neither_hold_nor_block_a_zone():
    c = claim("r3", 0.8, 0.0, now=5.0)
    peers, claims = {"r9": (0.1, 0.1), "r4": (2, 2)}, {"r4": ("Z", 1.0)}
    assert not c.must_wait(0.8, 0.0, peers, claims, broken={"r9", "r4"})


def test_the_claim_moves_on_to_the_next_zone_and_is_dropped_once_out():
    zones = {"A": (0.0, 0.0), "B": (1.2, 0.0)}
    c = rs.Claim("r1", zones)
    c.update(-1.0, 0.0, ["A", "B"], now=1.0)
    assert (c.zone, c.since) == ("A", 1.0)
    c.update(0.1, 0.0, ["B"], now=2.0)                             # A reached, B next
    assert (c.zone, c.since) == ("B", 2.0)
    c.update(2.0, 0.0, ["C"], now=3.0)
    assert c.zone == ""


# ---- a scripted merge conflict, real physics ------------------------------------------------
class Robot:
    def __init__(self, rid, model, pose, after, came_from=None):
        self.rid, self.sim = rid, AMRSim(model, peers=1)
        self.sim.set_pose(*pose)
        self.r = TaskRunner(robot_id=rid)
        self.r.last_node, self.r.came_from, self.r.queue = after, came_from, []

    def xy_yaw(self):
        (x, y, _), quat = self.sim.pose()
        return x, y, yaw_from_quat(*quat)


def run_pair(a, b, seconds, done):
    """Step two robots together, each seeing the other. Returns the closest they came."""
    closest, t = 9.0, 0.0
    for _ in range(int(seconds / 0.02)):
        poses = {rob.rid: rob.xy_yaw() for rob in (a, b)}
        claims = {rob.rid: (rob.r.claim.zone, rob.r.claim.since) for rob in (a, b)
                  if rob.r.claim.zone}
        for rob, other in ((a, b), (b, a)):
            ox, oy, oyaw = poses[other.rid]
            rob.sim.set_peer(0, ox, oy, oyaw)
            x, y, yaw = poses[rob.rid]
            rng = nearest(rob.sim.range_m(), gap_ahead(x, y, yaw, [(ox, oy)]))
            rob.sim.drive(*rob.r.command(x, y, yaw, rng, rob.sim.time, 90.0, [(ox, oy)], [],
                                         peers={other.rid: (ox, oy)}, claims=claims, wall=t))
        for rob in (a, b):
            rob.sim.step(0.02)
        t += 0.02
        closest = min(closest, math.dist(poses[a.rid][:2], poses[b.rid][:2]))
        if done():
            break
    return closest


def test_dock_exit_merge_conflict_clears_by_itself():
    """A charged robot leaves the dock just as a loop robot comes up to DOCK-OUT."""
    model = os.path.join(MODELS, "factory_robot.xml")
    docker = Robot("r2", model, (-4.8, -4.0, math.pi / 2), "DOCK-SE")
    docker.r.state, docker.r.queue = "leaving_dock", ["DOCK-HOLD", "DOCK-OUT"]
    loop = Robot("r7", model, (-6.2, -1.0, -math.pi / 2), "CNC-1")
    loop.r.assign("O1", "deliver", "packed order", "PACK-1", "PACK-1")
    closest = run_pair(docker, loop, 40, lambda: docker.r.state == "idle"
                       and loop.r.state == "loading")
    assert docker.r.state == "idle" and loop.r.state == "loading"
    assert closest > 0.5                                          # never touched


def test_aisle_exit_merge_conflict_clears_by_itself(layout, tmp_path):
    """narrow_aisle: a robot leaves aisle 2 at B2 just as a loop robot reaches B2."""
    layout("narrow_aisle")
    _, model = write_scene("narrow_aisle", MODELS, tmp_path)
    exiter = Robot("r4", model, (-1.2 + fm.KEEP_LEFT_M, -0.8, -math.pi / 2), "A2-S", "A2-N")
    exiter.r.assign("O1", "deliver", "picked tote", "PACK-2", "PACK-2")
    loop = Robot("r9", model, (-3.0, -2.2, 0.0), "B1")
    loop.r.assign("O2", "deliver", "picked tote", "PACK-3", "PACK-3")
    loaded = set()

    def done():
        loaded.update(rob.rid for rob in (exiter, loop) if rob.r.state == "loading")
        return len(loaded) == 2

    closest = run_pair(exiter, loop, 40, done)
    assert loaded == {"r4", "r9"}                                 # both got to their stations
    assert closest > 0.5
