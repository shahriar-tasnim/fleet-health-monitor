from builtin_interfaces.msg import Time
from fleet_core import FaultType, FleetMonitor, HealthState
from fleet_interfaces.msg import Heartbeat

from fleet_monitor.convert import heartbeat_from_msg, sec_to_time, summary_to_msg, time_to_sec


def test_time_round_trip():
    assert abs(time_to_sec(sec_to_time(12.25, Time)) - 12.25) < 1e-9


def test_heartbeat_msg_becomes_core_heartbeat():
    msg = Heartbeat(robot_id="r1", battery_pct=55.0, sensor_value=1.25,
                    motion_commanded=True, encoder_ticks=42, estop=False)
    msg.stamp = sec_to_time(3.5, Time)
    hb = heartbeat_from_msg(msg)
    assert (hb.robot_id, hb.stamp, hb.encoder_ticks) == ("r1", 3.5, 42)
    assert hb.motion_commanded is True


def test_summary_msg_lists_every_robot():
    mon = FleetMonitor()
    mon.register("r2")
    mon.register("r1")
    msg = summary_to_msg(mon, now=1.0)
    assert msg.total == 2 and msg.unknown == 2
    assert [r.robot_id for r in msg.robots] == ["r1", "r2"]
    assert msg.robots[0].state == HealthState.UNKNOWN.value
    assert FaultType  # imported for readers: fault names are FaultType values
