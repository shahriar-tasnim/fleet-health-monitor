from fleet_core import CRITICAL_FAULTS, FaultType, HealthState, Heartbeat


def test_heartbeat_holds_values():
    hb = Heartbeat("r1", stamp=10.0, battery_pct=80.0, sensor_value=1.5,
                   motion_commanded=True, encoder_ticks=100)
    assert hb.robot_id == "r1"
    assert hb.estop is False


def test_only_stall_and_estop_latch():
    assert CRITICAL_FAULTS == {FaultType.MOTOR_STALL, FaultType.ESTOP}


def test_states_exist():
    assert {s.value for s in HealthState} == {
        "UNKNOWN", "HEALTHY", "DEGRADED", "FAULTED", "OFFLINE"}
