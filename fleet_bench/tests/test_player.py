from fleet_bench.player import Action, Player
from fleet_bench.scenarios import Injection


def inj(iid, t_on, t_off, robots=("r1",), fault="MOTOR_STALL", radius=0.0, pick=0):
    return Injection(iid, "S4", "single_fault", fault, robots, t_on, t_off, radius, pick)


POSES = {"r1": (0, 0), "r2": (1, 0), "r3": (9, 9)}


def test_plays_on_then_off_with_clears_and_absolute_times():
    p = Player([inj("i1", 10, 30)])
    assert p.tick(100.0, POSES) == []                       # t0 = 100
    assert p.tick(110.0, POSES) == [Action("on", "r1", "MOTOR_STALL")]
    assert p.tick(120.0, POSES) == []
    assert p.tick(130.5, POSES) == [Action("off", "r1", "MOTOR_STALL"),
                                    Action("clear", "r1", "MOTOR_STALL"),
                                    Action("clear", "r1", "JAM")]
    (a,) = p.applied
    assert (a.t_on, a.t_off, a.robots) == (110.0, 130.5, ("r1",)) and p.done


def test_non_latching_fault_only_clears_jam():
    p = Player([inj("i1", 0, 5, fault="OBSTACLE")])
    p.tick(0.0, POSES)
    assert [a.kind + a.fault for a in p.tick(5.0, POSES)] == ["offOBSTACLE", "clearJAM"]


def test_zone_injection_picks_nearby_robots_at_run_time():
    p = Player([inj("i1", 0, 5, robots=(), fault="ESTOP", radius=2.0)], seed=1)
    acts = p.tick(0.0, POSES)
    robots = {a.robot for a in acts}
    assert robots in ({"r1", "r2"}, {"r3"}) and all(a.kind == "on" for a in acts)


def test_busy_robot_skips_the_overlapping_injection():
    p = Player([inj("i1", 0, 50), inj("i2", 10, 20)])
    p.tick(0.0, POSES)
    assert p.tick(10.0, POSES) == [] and [i.iid for i in p.skipped] == ["i2"]


def test_zone_with_no_poses_is_skipped():
    p = Player([inj("i1", 0, 5, robots=(), fault="ESTOP", radius=2.0)])
    assert p.tick(0.0, {}) == [] and len(p.skipped) == 1


def test_pair_injection_picks_two_neighbours_or_skips():
    p = Player([inj("i1", 0, 5, robots=(), fault="YIELD_LOOP", radius=2.0, pick=2)], seed=3)
    acts = p.tick(0.0, POSES)
    assert {a.robot for a in acts} == {"r1", "r2"}         # r3 has no neighbour in range
    lonely = Player([inj("i1", 0, 5, robots=(), fault="YIELD_LOOP", radius=2.0, pick=2)])
    assert lonely.tick(0.0, {"r1": (0, 0), "r2": (9, 9)}) == [] and len(lonely.skipped) == 1


def test_pair_pick_leaves_robots_a_later_fixed_injection_needs():
    p = Player([inj("i1", 0, 50, robots=(), fault="YIELD_LOOP", radius=2.0, pick=2),
                inj("i2", 10, 20, robots=("r2",))], seed=0)
    poses = {"r1": (0, 0), "r2": (1, 0), "r4": (0, 1)}
    assert {a.robot for a in p.tick(0.0, poses)} == {"r1", "r4"}
    assert p.tick(10.0, poses) == [Action("on", "r2", "MOTOR_STALL")]
