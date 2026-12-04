"""Per-robot health record. No ROS imports, ever."""
from dataclasses import dataclass, field
from typing import Optional, Set

from .models import CRITICAL_FAULTS, FaultType, HealthState, Heartbeat


@dataclass
class RobotHealth:
    robot_id: str
    last_heartbeat: Optional[Heartbeat] = None
    last_rx_time: Optional[float] = None      # when the monitor received it
    sensor_since: Optional[float] = None      # when sensor_value last changed
    state: HealthState = HealthState.UNKNOWN
    active_faults: Set[FaultType] = field(default_factory=set)
    latched_faults: Set[FaultType] = field(default_factory=set)

    def record(self, hb: Heartbeat, now: float) -> None:
        """Store a heartbeat and the time we received it."""
        prev = self.last_heartbeat
        if prev is None or hb.sensor_value != prev.sensor_value:
            self.sensor_since = now           # value changed: restart the freeze clock
        self.last_heartbeat = hb
        self.last_rx_time = now

    def compute_state(self) -> HealthState:
        """Apply the state rule, in priority order."""
        if self.latched_faults & CRITICAL_FAULTS:
            return HealthState.FAULTED
        if FaultType.HEARTBEAT_TIMEOUT in self.active_faults:
            return HealthState.OFFLINE
        if self.active_faults - {FaultType.HEARTBEAT_TIMEOUT}:
            return HealthState.DEGRADED
        if self.last_heartbeat is None:
            return HealthState.UNKNOWN
        return HealthState.HEALTHY
