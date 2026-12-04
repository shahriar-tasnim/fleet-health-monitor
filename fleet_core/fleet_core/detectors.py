"""Fault detectors: small pure functions. Time is always passed in."""
from .robot_health import RobotHealth


def heartbeat_timed_out(health: RobotHealth, now: float, timeout_s: float = 3.0) -> bool:
    """True when no heartbeat has been received for timeout_s seconds.

    A robot that never sent a heartbeat is UNKNOWN, not timed out.
    """
    if health.last_rx_time is None:
        return False
    return (now - health.last_rx_time) >= timeout_s
