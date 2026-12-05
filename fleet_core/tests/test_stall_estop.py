from fleet_core.detectors import estop_pressed, motor_stalled

from fleet_core import FaultType, HealthState, Heartbeat, RobotHealth


def hb(stamp, ticks=0, moving=True, estop=False):
    # sensor_value changes with time so the freeze detector never interferes
    return Heartbeat("r1", stamp=stamp, battery_pct=80.0, sensor_value=stamp,
                     motion_commanded=moving, encoder_ticks=ticks, estop=estop)


def update(health, now):
    """What FleetMonitor will do each tick (Step 5), done by hand here."""
    health.set_fault(FaultType.MOTOR_STALL, motor_stalled(health))
    health.set_fault(FaultType.ESTOP, estop_pressed(health))
    return health.compute_state()


def test_stall_at_2s_not_before():
    h = RobotHealth("r1")
    h.record(hb(0.0, ticks=100), now=0.0)
    h.record(hb(1.9, ticks=100), now=1.9)
    assert update(h, now=1.9) == HealthState.HEALTHY
    h.record(hb(2.0, ticks=100), now=2.0)
    assert update(h, now=2.0) == HealthState.FAULTED


def test_parked_robot_is_not_stalled():
    h = RobotHealth("r1")
    h.record(hb(0.0, ticks=100, moving=False), now=0.0)
    h.record(hb(10.0, ticks=100, moving=False), now=10.0)
    assert update(h, now=10.0) == HealthState.HEALTHY
    h.record(hb(10.5, ticks=100, moving=True), now=10.5)   # motion just started
    assert update(h, now=10.5) == HealthState.HEALTHY


def test_stall_stays_latched_until_cleared():
    h = RobotHealth("r1")
    h.record(hb(0.0, ticks=100), now=0.0)
    h.record(hb(2.0, ticks=100), now=2.0)
    assert update(h, now=2.0) == HealthState.FAULTED
    h.record(hb(2.5, ticks=150), now=2.5)                  # wheels move again
    assert update(h, now=2.5) == HealthState.FAULTED       # still latched
    ok, msg = h.clear_fault(FaultType.MOTOR_STALL)
    assert ok, msg
    assert update(h, now=2.6) == HealthState.HEALTHY


def test_stall_relatches_if_still_stalled():
    h = RobotHealth("r1")
    h.record(hb(0.0, ticks=100), now=0.0)
    h.record(hb(2.0, ticks=100), now=2.0)
    update(h, now=2.0)
    ok, _ = h.clear_fault(FaultType.MOTOR_STALL)
    assert ok
    h.record(hb(4.0, ticks=100), now=4.0)                  # wheels still stuck 2 s later
    assert update(h, now=4.0) == HealthState.FAULTED


def test_estop_clear_refused_while_pressed():
    h = RobotHealth("r1")
    h.record(hb(0.0, estop=True), now=0.0)
    assert update(h, now=0.0) == HealthState.FAULTED       # immediate
    ok, msg = h.clear_fault(FaultType.ESTOP)
    assert not ok and "still pressed" in msg
    h.record(hb(0.5, ticks=10, estop=False), now=0.5)      # operator releases it
    assert update(h, now=0.5) == HealthState.FAULTED       # released, but still latched
    ok, _ = h.clear_fault(FaultType.ESTOP)
    assert ok
    assert update(h, now=0.6) == HealthState.HEALTHY


def test_clearing_a_fault_that_is_not_latched_fails():
    h = RobotHealth("r1")
    ok, msg = h.clear_fault(FaultType.MOTOR_STALL)
    assert not ok and "not latched" in msg


def test_cleared_stall_needs_new_evidence_to_come_back():
    """Clearing right after the wheels are fixed must not re-raise from old heartbeats."""
    h = RobotHealth("r1")
    h.record(hb(0.0, ticks=100), now=0.0)
    h.record(hb(2.0, ticks=100), now=2.0)
    assert update(h, now=2.0) == HealthState.FAULTED
    assert h.clear_fault(FaultType.MOTOR_STALL)[0]
    assert update(h, now=2.1) == HealthState.HEALTHY      # no new heartbeat yet: stays clear
    h.record(hb(2.5, ticks=180), now=2.5)                  # wheels turning again
    assert update(h, now=2.5) == HealthState.HEALTHY
    h.record(hb(4.6, ticks=180), now=4.6)                  # jammed again for 2 s: back
    assert update(h, now=4.6) == HealthState.FAULTED
