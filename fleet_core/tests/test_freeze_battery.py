from fleet_core import FaultType, HealthState, Heartbeat, RobotHealth
from fleet_core.detectors import battery_low, sensor_frozen


def hb(stamp, sensor=1.0, battery=80.0):
    return Heartbeat("r1", stamp=stamp, battery_pct=battery, sensor_value=sensor,
                     motion_commanded=False, encoder_ticks=0)


def set_fault(health, fault, active):
    if active:
        health.active_faults.add(fault)
    else:
        health.active_faults.discard(fault)


def update(health, now):
    """What FleetMonitor will do each tick (Step 5), done by hand here."""
    set_fault(health, FaultType.SENSOR_FREEZE, sensor_frozen(health, now))
    set_fault(health, FaultType.LOW_BATTERY, battery_low(health))
    return health.compute_state()


def test_freeze_at_5s_of_identical_value():
    h = RobotHealth("r1")
    for t in (0.0, 1.0, 2.0, 3.0, 4.0, 4.9):
        h.record(hb(t, sensor=1.0), now=t)
    assert update(h, now=4.9) == HealthState.HEALTHY
    h.record(hb(5.0, sensor=1.0), now=5.0)
    assert update(h, now=5.0) == HealthState.DEGRADED
    assert FaultType.SENSOR_FREEZE in h.active_faults


def test_freeze_cleared_by_a_change():
    h = RobotHealth("r1")
    h.record(hb(0.0, sensor=1.0), now=0.0)
    h.record(hb(6.0, sensor=1.0), now=6.0)
    assert update(h, now=6.0) == HealthState.DEGRADED
    h.record(hb(6.5, sensor=1.0001), now=6.5)
    assert update(h, now=6.5) == HealthState.HEALTHY


def test_low_battery_under_20():
    h = RobotHealth("r1")
    h.record(hb(0.0, sensor=0.0, battery=20.0), now=0.0)
    assert update(h, now=0.0) == HealthState.HEALTHY     # exactly 20 is not low
    h.record(hb(0.5, sensor=0.1, battery=19.9), now=0.5)
    assert update(h, now=0.5) == HealthState.DEGRADED


def test_low_battery_clears_only_above_25():
    h = RobotHealth("r1")
    h.record(hb(0.0, sensor=0.0, battery=15.0), now=0.0)
    assert update(h, now=0.0) == HealthState.DEGRADED
    h.record(hb(0.5, sensor=0.1, battery=22.0), now=0.5)
    assert update(h, now=0.5) == HealthState.DEGRADED    # above 20 but not 25: still low
    h.record(hb(1.0, sensor=0.2, battery=25.0), now=1.0)
    assert update(h, now=1.0) == HealthState.DEGRADED    # exactly 25 is not "above"
    h.record(hb(1.5, sensor=0.3, battery=25.1), now=1.5)
    assert update(h, now=1.5) == HealthState.HEALTHY
