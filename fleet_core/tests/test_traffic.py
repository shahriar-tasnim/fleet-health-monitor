"""NO_PROGRESS and JAM: robots that are healthy but not getting anywhere."""
import pytest
from fleet_core.alerts import CRITICAL, SEVERITY, WARNING

from fleet_core import FaultType, FleetMonitor, HealthState, Heartbeat, find_jams


class Fleet:
    """A fleet in a test: each robot's remaining route, who it waits for, and if it moves."""

    def __init__(self, **kw):
        self.mon = FleetMonitor(**kw)
        self.t = 0.0
        self.robots = {}            # id -> dict(remaining, blocked_by, moving, estop)
        self.ticks = {}

    def set(self, rid, remaining=-1.0, blocked_by="", moving=True, estop=False):
        self.robots[rid] = {"remaining": remaining, "blocked_by": blocked_by,
                            "moving": moving, "estop": estop}

    def run(self, seconds, step=0.5, closer_per_s=0.0):
        end = self.t + seconds
        events = []
        while self.t < end - 1e-9:
            self.t = round(self.t + step, 6)
            for rid, r in self.robots.items():
                if r["moving"]:
                    self.ticks[rid] = self.ticks.get(rid, 0) + 50
                if r["remaining"] >= 0 and closer_per_s:
                    r["remaining"] = max(0.0, r["remaining"] - closer_per_s * step)
                self.mon.ingest(Heartbeat(rid, self.t, 80.0, self.t, r["moving"],
                                          self.ticks.get(rid, 0), r["estop"],
                                          r["remaining"], r["blocked_by"]), now=self.t)
            events += self.mon.evaluate(now=self.t)
        return events

    def faults(self, rid):
        h = self.mon.robots[rid]
        return {f.value for f in h.active_faults | h.latched_faults}

    def state(self, rid):
        return self.mon.robots[rid].state


# ---- NO_PROGRESS -----------------------------------------------------------------------------
def test_a_robot_getting_closer_is_fine():
    f = Fleet()
    f.set("r1", remaining=30.0)
    f.run(40, closer_per_s=0.4)
    assert f.state("r1") == HealthState.HEALTHY


def test_no_progress_for_20_s_degrades_even_without_a_motor_command():
    """The r8 case: waiting with wheels still (no stall), destination no closer."""
    f = Fleet()
    f.set("r8", remaining=12.0, moving=False)
    f.run(19.5)
    assert f.state("r8") == HealthState.HEALTHY
    events = f.run(1.0)
    assert [(e.robot_id, e.fault, e.detail) for e in events] == \
        [("r8", FaultType.NO_PROGRESS, "raised")]
    assert f.state("r8") == HealthState.DEGRADED


def test_driving_the_wrong_way_is_no_progress_too():
    f = Fleet(no_progress_s=10.0)
    f.set("r8", remaining=5.0)
    f.run(0.5)
    f.robots["r8"]["remaining"] = 5.4                    # wheels turn, but further away
    f.run(11.0)
    assert "NO_PROGRESS" in f.faults("r8")


def test_progress_clears_it_and_a_new_leg_restarts_the_clock():
    f = Fleet(no_progress_s=10.0)
    f.set("r1", remaining=8.0)
    f.run(11.0)
    assert "NO_PROGRESS" in f.faults("r1")
    f.robots["r1"]["remaining"] = 7.0                    # moves on
    f.run(0.5)
    assert "NO_PROGRESS" not in f.faults("r1")
    f.robots["r1"]["remaining"] = 20.0                   # new leg (or once round the loop)
    f.run(9.0)
    assert "NO_PROGRESS" not in f.faults("r1")


def test_no_destination_means_no_progress_check():
    f = Fleet(no_progress_s=5.0)
    f.set("r1", remaining=-1.0, moving=False)            # idle, loading or charging
    f.run(30)
    assert f.state("r1") == HealthState.HEALTHY


def test_an_estopped_robot_is_not_also_reported_as_no_progress():
    f = Fleet(no_progress_s=5.0)
    f.set("r1", remaining=9.0, moving=False, estop=True)
    f.run(30)
    assert f.faults("r1") == {"ESTOP"}


# ---- JAM -------------------------------------------------------------------------------------
def queue_behind(f, root, *behind, root_moving=False):
    f.set(root, remaining=6.0, moving=root_moving)
    prev = root
    for rid in behind:
        f.set(rid, remaining=9.0, blocked_by=prev, moving=False)
        prev = rid


def test_two_robots_queued_behind_a_stopped_robot_is_a_jam_on_the_root():
    f = Fleet(jam_s=15.0, no_progress_s=1000)
    queue_behind(f, "r3", "r5", "r9")
    f.run(14.5)
    assert "JAM" not in f.faults("r3")
    events = f.run(1.0)
    assert ("r3", FaultType.JAM, "raised") in [(e.robot_id, e.fault, e.detail) for e in events]
    assert f.mon.jams["r3"].queued == ("r5", "r9")
    assert "JAM" not in f.faults("r5") and "JAM" not in f.faults("r9")
    assert f.state("r3") == HealthState.DEGRADED


def test_one_robot_waiting_is_not_a_jam():
    f = Fleet(jam_s=5.0, no_progress_s=1000)
    queue_behind(f, "r3", "r5")
    f.run(30)
    assert f.mon.jams == {}


def test_a_queue_behind_a_moving_robot_is_slow_traffic_not_a_jam():
    f = Fleet(jam_s=5.0, no_progress_s=1000)
    queue_behind(f, "r3", "r5", "r9", root_moving=True)
    f.run(30)
    assert f.mon.jams == {}


def test_robots_waiting_for_each_other_in_a_circle_is_a_deadlock():
    f = Fleet(jam_s=5.0, no_progress_s=1000)
    f.set("r4", remaining=3.0, blocked_by="r7", moving=False)
    f.set("r7", remaining=3.0, blocked_by="r4", moving=False)
    f.run(6)
    jam = f.mon.jams["r4"]
    assert jam.deadlock and jam.queued == ("r7",)
    assert "JAM" in f.faults("r4") and "JAM" not in f.faults("r7")


def test_a_broken_root_is_not_a_jam():
    f = Fleet(jam_s=5.0, no_progress_s=1000)
    queue_behind(f, "r3", "r5", "r9")
    f.robots["r3"]["estop"] = True
    f.run(30)
    assert f.state("r3") == HealthState.FAULTED and "JAM" not in f.faults("r3")


def test_the_jam_clears_when_the_queue_moves_on():
    f = Fleet(jam_s=5.0, no_progress_s=1000)
    queue_behind(f, "r3", "r5", "r9")
    f.run(6)
    for rid in ("r3", "r5", "r9"):
        f.robots[rid].update(blocked_by="", moving=True)
    events = f.run(0.5)
    assert ("r3", FaultType.JAM, "cleared") in [(e.robot_id, e.fault, e.detail) for e in events]
    assert f.state("r3") == HealthState.HEALTHY


def test_a_jam_that_lasts_60_s_faults_the_root_for_an_operator():
    f = Fleet(jam_s=5.0, jam_fault_s=60.0, no_progress_s=1000)
    queue_behind(f, "r3", "r5", "r9")
    f.run(5 + 59)
    assert f.state("r3") == HealthState.DEGRADED
    f.run(1.5)
    assert f.state("r3") == HealthState.FAULTED and "JAM" in f.faults("r3")
    for rid in ("r5", "r9"):                              # the others drive round it now
        f.robots[rid].update(blocked_by="", moving=True)
    f.run(5)
    assert f.state("r3") == HealthState.FAULTED            # latched until an operator clears it
    ok, _ = f.mon.clear_fault("r3", FaultType.JAM, now=f.t)
    assert ok and f.state("r3") == HealthState.HEALTHY


def test_find_jams_ignores_short_waits_and_offline_waiters():
    f = Fleet(jam_s=5.0, no_progress_s=1000)
    queue_behind(f, "r3", "r5", "r9")
    f.run(3)
    assert find_jams(f.mon.robots, f.t, hold_s=5.0) == {}
    f.run(3)
    assert set(find_jams(f.mon.robots, f.t, hold_s=5.0)) == {"r3"}
    assert find_jams(f.mon.robots, f.t, hold_s=5.0, min_queue=3) == {}


@pytest.mark.parametrize("fault, severity", [("JAM", CRITICAL), ("NO_PROGRESS", WARNING)])
def test_traffic_faults_go_through_the_alerts(fault, severity):
    assert SEVERITY[fault] == severity


def test_the_robot_behind_a_newly_faulted_root_is_not_blamed_at_once():
    """r3 goes FAULTED after a long jam; r5 behind it stops waiting for it (it is about
    to drive round). r5 has stood still for a minute, but it only just stopped queueing."""
    f = Fleet(jam_s=5.0, jam_fault_s=20.0, no_progress_s=1000)
    queue_behind(f, "r3", "r5", "r9", "r11")
    f.run(26)
    assert f.state("r3") == HealthState.FAULTED
    f.robots["r5"]["blocked_by"] = ""                     # planning its way round r3
    f.run(4)
    assert "JAM" not in f.faults("r5")
    f.run(2)                                              # ...but stuck there for 5 s+: a jam
    assert "JAM" in f.faults("r5")


def test_latching_a_jam_is_logged_as_its_own_event():
    f = Fleet(jam_s=5.0, jam_fault_s=10.0, no_progress_s=1000)
    queue_behind(f, "r3", "r5", "r9")
    events = f.run(16)
    assert ("r3", FaultType.JAM, "latched: operator needed") in \
        [(e.robot_id, e.fault, e.detail) for e in events]
