from fleet_core import FaultType, FleetMonitor, HealthState, Heartbeat


def hb(robot_id, stamp, battery=80.0, ticks=None, moving=False, estop=False):
    # sensor_value and ticks change with time by default, so nothing is frozen or stalled
    return Heartbeat(robot_id, stamp=stamp, battery_pct=battery, sensor_value=stamp,
                     motion_commanded=moving,
                     encoder_ticks=int(stamp * 100) if ticks is None else ticks,
                     estop=estop)


def run(mon, robot_id, start, end, step=0.5, **kw):
    """Send a heartbeat every `step` seconds and evaluate after each one."""
    t = start
    while t <= end + 1e-9:
        mon.ingest(hb(robot_id, t, **kw), now=t)
        mon.evaluate(now=t)
        t = round(t + step, 6)


def test_registered_robot_is_unknown():
    mon = FleetMonitor()
    mon.register("r1")
    mon.evaluate(now=100.0)
    assert mon.robots["r1"].state == HealthState.UNKNOWN
    assert mon.events == []


def test_one_event_per_transition_no_duplicates():
    mon = FleetMonitor()
    mon.ingest(hb("r1", 0.0), now=0.0)
    events = mon.evaluate(now=0.0)
    assert [(e.old_state, e.new_state) for e in events] == [
        (HealthState.UNKNOWN, HealthState.HEALTHY)]
    run(mon, "r1", 0.5, 5.0)                          # healthy for 5 s
    assert len(mon.events) == 1                       # nothing new


def test_offline_raised_once_and_recovered_once():
    mon = FleetMonitor()
    run(mon, "r1", 0.0, 1.0)
    for t in (2.0, 4.0, 6.0, 8.0, 10.0):              # silent for 9 s
        mon.evaluate(now=t)
    run(mon, "r1", 10.5, 11.0)                        # back
    timeout_events = [e for e in mon.events if e.fault == FaultType.HEARTBEAT_TIMEOUT]
    assert [e.detail for e in timeout_events] == ["raised", "cleared"]
    assert timeout_events[0].new_state == HealthState.OFFLINE
    assert timeout_events[1].new_state == HealthState.HEALTHY
    assert not any(e.fault == FaultType.SENSOR_FREEZE for e in mon.events)


def test_priority_faulted_beats_offline_beats_degraded():
    mon = FleetMonitor()
    run(mon, "estop", 0.0, 1.0, estop=True)           # FAULTED, then goes silent
    run(mon, "lowbat", 0.0, 1.0, battery=10.0)        # DEGRADED, then goes silent
    assert mon.robots["lowbat"].state == HealthState.DEGRADED
    mon.evaluate(now=10.0)
    assert mon.robots["estop"].state == HealthState.FAULTED   # latched beats silent
    assert mon.robots["lowbat"].state == HealthState.OFFLINE  # silent beats degraded


def test_operator_clear_through_the_monitor():
    mon = FleetMonitor()
    run(mon, "r1", 0.0, 2.0, ticks=100, moving=True)  # wheels stuck for 2 s
    assert mon.robots["r1"].state == HealthState.FAULTED
    run(mon, "r1", 2.5, 3.0, moving=True)             # wheels free again, still latched
    assert mon.robots["r1"].state == HealthState.FAULTED
    ok, msg = mon.clear_fault("r1", FaultType.MOTOR_STALL, now=3.1)
    assert ok, msg
    assert mon.robots["r1"].state == HealthState.HEALTHY
    assert mon.events[-1].detail == "cleared by operator"
    ok, msg = mon.clear_fault("nope", FaultType.ESTOP, now=3.2)
    assert not ok and "unknown robot" in msg


def test_summary_counts_add_up():
    mon = FleetMonitor()
    mon.register("waiting")
    run(mon, "ok", 0.0, 1.0)
    run(mon, "lowbat", 0.0, 1.0, battery=10.0)
    run(mon, "estop", 0.0, 1.0, estop=True)
    s = mon.summary()
    assert s["UNKNOWN"] == 1 and s["HEALTHY"] == 1
    assert s["DEGRADED"] == 1 and s["FAULTED"] == 1 and s["OFFLINE"] == 0
    assert sum(v for k, v in s.items() if k != "total") == s["total"] == 4


def test_silent_moving_robot_is_offline_not_stalled():
    mon = FleetMonitor()
    run(mon, "r1", 0.0, 1.0, moving=True)             # driving normally
    for t in (2.0, 3.0, 3.5, 4.0, 5.0, 8.0):          # then silent
        mon.evaluate(now=t)
    assert mon.robots["r1"].state == HealthState.OFFLINE
    assert not any(e.fault == FaultType.MOTOR_STALL for e in mon.events)
