"""Fault detectors: small pure functions. Time is always passed in."""
from .models import FaultType
from .robot_health import RobotHealth


def heartbeat_timed_out(health: RobotHealth, now: float, timeout_s: float = 3.0) -> bool:
    """True when no heartbeat has been received for timeout_s seconds.

    A robot that never sent a heartbeat is UNKNOWN, not timed out.
    """
    if health.last_rx_time is None:
        return False
    return (now - health.last_rx_time) >= timeout_s


def sensor_frozen(health: RobotHealth, window_s: float = 5.0) -> bool:
    """True when sensor_value has been exactly the same for window_s seconds.

    A real sensor always has a little noise, so an identical value means it is stuck.
    Measured up to the latest heartbeat, not up to now: no data is not evidence.
    """
    if health.sensor_since is None or health.last_rx_time is None:
        return False
    return (health.last_rx_time - health.sensor_since) >= window_s


def battery_low(health: RobotHealth, low_pct: float = 20.0, clear_pct: float = 25.0) -> bool:
    """True when the battery is low, with hysteresis.

    Raise below low_pct; once raised, stay raised until the battery is above clear_pct.
    """
    hb = health.last_heartbeat
    if hb is None:
        return False
    if FaultType.LOW_BATTERY in health.active_faults:
        return hb.battery_pct <= clear_pct
    return hb.battery_pct < low_pct


def motor_stalled(health: RobotHealth, window_s: float = 2.0) -> bool:
    """True when motion is commanded but the encoders have not moved for window_s seconds.

    Measured up to the latest heartbeat, not up to now: a silent robot is OFFLINE, not stalled.
    """
    hb = health.last_heartbeat
    if hb is None or not hb.motion_commanded or health.encoder_since is None:
        return False
    return (health.last_rx_time - health.encoder_since) >= window_s


def estop_pressed(health: RobotHealth) -> bool:
    """True when the robot reports its E-stop is pressed."""
    hb = health.last_heartbeat
    return hb is not None and hb.estop


def no_progress(health: RobotHealth, window_s: float = 20.0) -> bool:
    """True when it has had somewhere to drive for window_s seconds without getting closer.

    Catches robots that are healthy but stuck: waiting for ever, or driving the wrong way,
    even with no motor command (so the stall detector cannot see it). A robot already
    E-stopped or FAULTED is not reported again.
    """
    hb = health.last_heartbeat
    if hb is None or health.progress_since is None or hb.estop or health.latched_faults:
        return False
    return (health.last_rx_time - health.progress_since) >= window_s
