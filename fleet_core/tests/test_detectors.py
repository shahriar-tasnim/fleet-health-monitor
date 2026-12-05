from fleet_core.detectors import heartbeat_timed_out

from fleet_core import FaultType, HealthState, Heartbeat, RobotHealth


def hb(stamp, **kw):
    values = {"battery_pct": 80.0, "sensor_value": 1.0,
                  "motion_commanded": False, "encoder_ticks": 0}
    values.update(kw)
    return Heartbeat("r1", stamp=stamp, **values)


def update_timeout(health, now):
    """What FleetMonitor will do each tick (Step 5), done by hand here."""
    if heartbeat_timed_out(health, now):
        health.active_faults.add(FaultType.HEARTBEAT_TIMEOUT)
    else:
        health.active_faults.discard(FaultType.HEARTBEAT_TIMEOUT)
    return health.compute_state()


def test_unknown_before_first_heartbeat():
    h = RobotHealth("r1")
    assert update_timeout(h, now=100.0) == HealthState.UNKNOWN


def test_offline_at_3s_not_before():
    h = RobotHealth("r1")
    h.record(hb(10.0), now=10.0)
    assert update_timeout(h, now=12.9) == HealthState.HEALTHY
    assert update_timeout(h, now=13.0) == HealthState.OFFLINE


def test_recovers_on_next_heartbeat():
    h = RobotHealth("r1")
    h.record(hb(10.0), now=10.0)
    assert update_timeout(h, now=20.0) == HealthState.OFFLINE
    h.record(hb(20.5), now=20.5)
    assert update_timeout(h, now=20.6) == HealthState.HEALTHY
