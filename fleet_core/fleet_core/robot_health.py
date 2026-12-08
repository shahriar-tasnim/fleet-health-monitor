"""Per-robot health record. No ROS imports, ever."""
from dataclasses import dataclass, field

from .models import CRITICAL_FAULTS, FaultType, HealthState, Heartbeat

PROGRESS_STEP_M = 0.3      # getting this much closer counts as progress
NEW_LEG_M = 2.0            # the route got this much longer: a new leg (or once round the loop)


@dataclass
class RobotHealth:
    robot_id: str
    last_heartbeat: Heartbeat | None = None
    last_rx_time: float | None = None      # when the monitor received it
    sensor_since: float | None = None      # when sensor_value last changed
    encoder_since: float | None = None     # when the wheels last moved, or motion started
    moved_since: float | None = None       # when the wheels last turned, commanded or not
    progress_best: float | None = None     # shortest route_remaining_m seen on this leg
    progress_since: float | None = None    # when it last got PROGRESS_STEP_M closer
    blocked_since: float | None = None     # when it started waiting for another robot
    free_since: float | None = None        # when it stopped waiting for one (or first heard)
    jam_since: float | None = None         # when other robots started queueing behind it
    state: HealthState = HealthState.UNKNOWN
    active_faults: set[FaultType] = field(default_factory=set)
    latched_faults: set[FaultType] = field(default_factory=set)

    def record(self, hb: Heartbeat, now: float) -> None:
        """Store a heartbeat and the time we received it."""
        prev = self.last_heartbeat
        if prev is None or hb.sensor_value != prev.sensor_value:
            self.sensor_since = now           # value changed: restart the freeze clock
        if prev is None or hb.encoder_ticks != prev.encoder_ticks or not prev.motion_commanded:
            self.encoder_since = now          # wheels moved, or motion just started: restart the stall clock
        if prev is None or hb.encoder_ticks != prev.encoder_ticks:
            self.moved_since = now
        self._record_progress(hb.route_remaining_m, now)
        if not hb.blocked_by:
            if self.blocked_since is not None or self.free_since is None:
                self.free_since = now
            self.blocked_since = None
        elif self.blocked_since is None:
            self.blocked_since = now
        self.last_heartbeat = hb
        self.last_rx_time = now

    def _record_progress(self, remaining: float, now: float) -> None:
        if remaining < 0:                     # nowhere to go (idle, loading, charging)
            self.progress_best = self.progress_since = None
        elif (self.progress_best is None or remaining < self.progress_best - PROGRESS_STEP_M
              or remaining > self.progress_best + NEW_LEG_M):
            self.progress_best, self.progress_since = remaining, now

    def blocked_s(self) -> float:
        """How long it has been waiting for another robot (0 if it is not waiting)."""
        if self.blocked_since is None or self.last_rx_time is None:
            return 0.0
        return self.last_rx_time - self.blocked_since

    def set_fault(self, fault: FaultType, active: bool) -> None:
        """Raise or drop a fault. Critical faults also latch, and stay latched."""
        if active:
            self.active_faults.add(fault)
            if fault in CRITICAL_FAULTS:
                self.latched_faults.add(fault)
        else:
            self.active_faults.discard(fault)

    def clear_fault(self, fault: FaultType) -> tuple[bool, str]:
        """Operator action: unlatch a critical fault. Returns (success, message)."""
        if fault not in self.latched_faults:
            return False, f"{fault.value} is not latched on {self.robot_id}"
        if fault == FaultType.ESTOP and self.last_heartbeat and self.last_heartbeat.estop:
            return False, f"E-stop is still pressed on {self.robot_id}"
        self.latched_faults.discard(fault)
        self.active_faults.discard(fault)
        if fault == FaultType.JAM:
            self.jam_since = None             # a new jam needs the full time again
        if fault == FaultType.MOTOR_STALL:
            # Old heartbeats already proved the stall; start a fresh window so only new
            # evidence (2 more seconds without wheel movement) can raise it again.
            self.encoder_since = self.last_rx_time
        return True, f"{fault.value} cleared on {self.robot_id}"

    def compute_state(self) -> HealthState:
        """Apply the state rule, in priority order."""
        if self.latched_faults:               # critical faults, or a jam left for an operator
            return HealthState.FAULTED
        if FaultType.HEARTBEAT_TIMEOUT in self.active_faults:
            return HealthState.OFFLINE
        if self.active_faults - {FaultType.HEARTBEAT_TIMEOUT}:
            return HealthState.DEGRADED
        if self.last_heartbeat is None:
            return HealthState.UNKNOWN
        return HealthState.HEALTHY
