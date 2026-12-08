"""Plain data types for fleet health. No ROS imports, ever."""
from dataclasses import dataclass
from enum import Enum


class HealthState(str, Enum):
    UNKNOWN = "UNKNOWN"     # registered, no heartbeat yet
    HEALTHY = "HEALTHY"     # on time, no active faults
    DEGRADED = "DEGRADED"   # non-critical fault active
    FAULTED = "FAULTED"     # critical fault latched, operator must clear
    OFFLINE = "OFFLINE"     # heartbeat timeout, auto-recovers


class FaultType(str, Enum):
    HEARTBEAT_TIMEOUT = "HEARTBEAT_TIMEOUT"
    SENSOR_FREEZE = "SENSOR_FREEZE"
    MOTOR_STALL = "MOTOR_STALL"
    LOW_BATTERY = "LOW_BATTERY"
    ESTOP = "ESTOP"
    NO_PROGRESS = "NO_PROGRESS"     # has somewhere to go, but is not getting any closer
    JAM = "JAM"                     # other robots are queued behind it and it is not moving


# Faults that latch: they stay until an operator clears them.
CRITICAL_FAULTS = frozenset({FaultType.MOTOR_STALL, FaultType.ESTOP})


@dataclass(frozen=True)
class Heartbeat:
    """One status report from one robot."""
    robot_id: str
    stamp: float            # seconds, supplied by the caller (time is injected)
    battery_pct: float
    sensor_value: float
    motion_commanded: bool
    encoder_ticks: int
    estop: bool = False
    # Traffic (optional; robots without jobs leave the defaults):
    route_remaining_m: float = -1.0     # drive left to its destination; negative = none
    blocked_by: str = ""                # the robot it is waiting for, if it is waiting
