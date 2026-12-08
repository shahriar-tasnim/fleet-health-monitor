"""Translate between ROS messages and fleet_core types. Nothing else lives here."""
from fleet_interfaces.msg import FleetSummary, HealthEvent, Heartbeat, RobotState

import fleet_core


def time_to_sec(t) -> float:
    return t.sec + t.nanosec * 1e-9


def sec_to_time(seconds: float, time_msg_type):
    t = time_msg_type()
    t.sec = int(seconds)
    t.nanosec = round((seconds - int(seconds)) * 1e9) % 1_000_000_000
    return t


def heartbeat_from_msg(msg: Heartbeat) -> fleet_core.Heartbeat:
    return fleet_core.Heartbeat(
        robot_id=msg.robot_id,
        stamp=time_to_sec(msg.stamp),
        battery_pct=float(msg.battery_pct),
        sensor_value=float(msg.sensor_value),
        motion_commanded=bool(msg.motion_commanded),
        encoder_ticks=int(msg.encoder_ticks),
        estop=bool(msg.estop),
        route_remaining_m=float(msg.route_remaining_m),
        blocked_by=msg.blocked_by,
    )


def event_to_msg(event: fleet_core.HealthEvent, zone: str = "") -> HealthEvent:
    msg = HealthEvent()
    msg.stamp = sec_to_time(event.stamp, type(msg.stamp))
    msg.robot_id = event.robot_id
    msg.old_state = event.old_state.value
    msg.new_state = event.new_state.value
    msg.fault = event.fault.value if event.fault else ""
    msg.detail = event.detail
    msg.zone = zone
    return msg


def summary_to_msg(monitor: fleet_core.FleetMonitor, now: float) -> FleetSummary:
    counts = monitor.summary()
    msg = FleetSummary()
    msg.stamp = sec_to_time(now, type(msg.stamp))
    msg.unknown = counts["UNKNOWN"]
    msg.healthy = counts["HEALTHY"]
    msg.degraded = counts["DEGRADED"]
    msg.faulted = counts["FAULTED"]
    msg.offline = counts["OFFLINE"]
    msg.total = counts["total"]
    for robot_id in sorted(monitor.robots):
        h = monitor.robots[robot_id]
        msg.robots.append(RobotState(
            robot_id=robot_id,
            state=h.state.value,
            active_faults=sorted(f.value for f in h.active_faults),
            latched_faults=sorted(f.value for f in h.latched_faults),
        ))
    return msg
