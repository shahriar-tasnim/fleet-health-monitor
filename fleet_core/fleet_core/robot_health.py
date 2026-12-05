"""Per-robot health record. No ROS imports, ever."""
from dataclasses import dataclass, field
from typing import Optional, Set, Tuple

from .models import CRITICAL_FAULTS, FaultType, HealthState, Heartbeat


@dataclass
class RobotHealth:
    robot_id: str
    last_heartbeat: Optional[Heartbeat] = None
    last_rx_time: Optional[float] = None      # when the monitor received it
    sensor_since: Optional[float] = None      # when sensor_value last changed
    encoder_since: Optional[float] = None     # when the wheels last moved, or motion started
    state: HealthState = HealthState.UNKNOWN
    active_faults: Set[FaultType] = field(default_factory=set)
    latched_faults: Set[FaultType] = field(default_factory=set)

    def record(self, hb: Heartbeat, now: float) -> None:
        """Store a heartbeat and the time we received it."""
        prev = self.last_heartbeat
        if prev is None or hb.sensor_value != prev.sensor_value:
            self.sensor_since = now           # value changed: restart the freeze clock
        if prev is None or hb.encoder_ticks != prev.encoder_ticks or not prev.motion_commanded:
            self.encoder_since = now          # wheels moved, or motion just started: restart the stall clock
        self.last_heartbeat = hb
        self.last_rx_time = now

    def set_fault(self, fault: FaultType, active: bool) -> None:
        """Raise or drop a fault. Critical faults also latch, and stay latched."""
        if active:
            self.active_faults.add(fault)
            if fault in CRITICAL_FAULTS:
                self.latched_faults.add(fault)
        else:
            self.active_faults.discard(fault)

    def clear_fault(self, fault: FaultType) -> Tuple[bool, str]:
        """Operator action: unlatch a critical fault. Returns (success, message)."""
        if fault not in self.latched_faults:
            return False, f"{fault.value} is not latched on {self.robot_id}"
        if fault == FaultType.ESTOP and self.last_heartbeat and self.last_heartbeat.estop:
            return False, f"E-stop is still pressed on {self.robot_id}"
        self.latched_faults.discard(fault)
        self.active_faults.discard(fault)
        if fault == FaultType.MOTOR_STALL:
            # Old heartbeats already proved the stall; start a fresh window so only new
            # evidence (2 more seconds without wheel movement) can raise it again.
            self.encoder_since = self.last_rx_time
        return True, f"{fault.value} cleared on {self.robot_id}"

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
