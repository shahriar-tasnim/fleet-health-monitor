"""FleetMonitor: runs every detector for every robot and logs what changed.

No ROS imports, ever. The ROS node in Week 2 is a thin wrapper around this class.
"""
from dataclasses import dataclass

from . import detectors, traffic
from .models import FaultType, HealthState, Heartbeat
from .robot_health import RobotHealth


@dataclass(frozen=True)
class HealthEvent:
    """One thing that changed: a fault raised or cleared, or a state change."""
    stamp: float
    robot_id: str
    old_state: HealthState
    new_state: HealthState
    fault: FaultType | None
    detail: str


class FleetMonitor:
    def __init__(self, timeout_s=3.0, freeze_s=5.0, stall_s=2.0,
                 low_battery_pct=20.0, battery_clear_pct=25.0,
                 no_progress_s=20.0, jam_s=15.0, jam_queue=2, jam_fault_s=60.0):
        self.timeout_s = timeout_s
        self.freeze_s = freeze_s
        self.stall_s = stall_s
        self.low_battery_pct = low_battery_pct
        self.battery_clear_pct = battery_clear_pct
        self.no_progress_s = no_progress_s
        self.jam_s, self.jam_queue = jam_s, jam_queue
        # A jam that lasts this long (the robot was nudged and is still stuck) is latched:
        # the robot goes FAULTED, its order goes to another robot, the others drive round it,
        # and an operator has to look at it. 0 = never latch.
        self.jam_fault_s = jam_fault_s
        self.jams: dict[str, traffic.Jam] = {}
        self.robots: dict[str, RobotHealth] = {}
        self.events: list[HealthEvent] = []

    def register(self, robot_id: str) -> RobotHealth:
        """Add a robot (UNKNOWN until its first heartbeat). Safe to call twice."""
        if robot_id not in self.robots:
            self.robots[robot_id] = RobotHealth(robot_id)
        return self.robots[robot_id]

    def ingest(self, hb: Heartbeat, now: float) -> None:
        """Store a heartbeat. `now` is when the monitor received it."""
        self.register(hb.robot_id).record(hb, now)

    def evaluate(self, now: float) -> list[HealthEvent]:
        """Run every detector on every robot. Returns only the new events."""
        new_events: list[HealthEvent] = []
        self.jams = traffic.find_jams(self.robots, now, self.jam_s, self.jam_queue)
        for h in self.robots.values():
            before = h.active_faults | h.latched_faults
            old_state = h.state

            timed_out = detectors.heartbeat_timed_out(h, now, self.timeout_s)
            h.set_fault(FaultType.HEARTBEAT_TIMEOUT, timed_out)
            h.set_fault(FaultType.SENSOR_FREEZE,
                        detectors.sensor_frozen(h, self.freeze_s))
            h.set_fault(FaultType.LOW_BATTERY, detectors.battery_low(
                h, self.low_battery_pct, self.battery_clear_pct))
            h.set_fault(FaultType.MOTOR_STALL, detectors.motor_stalled(h, self.stall_s))
            h.set_fault(FaultType.ESTOP, detectors.estop_pressed(h))
            h.set_fault(FaultType.NO_PROGRESS, detectors.no_progress(h, self.no_progress_s))
            self._jam(h, h.robot_id in self.jams, now)

            after = h.active_faults | h.latched_faults
            h.state = h.compute_state()

            for fault in sorted(after - before):
                new_events.append(HealthEvent(now, h.robot_id, old_state, h.state, fault, "raised"))
            for fault in sorted(before - after):
                new_events.append(HealthEvent(now, h.robot_id, old_state, h.state, fault, "cleared"))
            if before == after and h.state != old_state:
                if FaultType.JAM in h.latched_faults and old_state != HealthState.FAULTED:
                    new_events.append(HealthEvent(now, h.robot_id, old_state, h.state,
                                                  FaultType.JAM, "latched: operator needed"))
                else:
                    new_events.append(HealthEvent(now, h.robot_id, old_state, h.state, None,
                                                  "state change"))

        self.events.extend(new_events)
        return new_events

    def _jam(self, h: RobotHealth, jammed: bool, now: float) -> None:
        if FaultType.JAM in h.latched_faults:
            return                            # waiting for an operator
        h.set_fault(FaultType.JAM, jammed)
        if not jammed:
            h.jam_since = None
            return
        if h.jam_since is None:
            h.jam_since = now
        if self.jam_fault_s and now - h.jam_since >= self.jam_fault_s:
            h.latched_faults.add(FaultType.JAM)

    def clear_fault(self, robot_id: str, fault: FaultType, now: float) -> tuple[bool, str]:
        """Operator action. Returns (success, message) and logs an event on success."""
        h = self.robots.get(robot_id)
        if h is None:
            return False, f"unknown robot {robot_id}"
        ok, msg = h.clear_fault(fault)
        if ok:
            old_state = h.state
            h.state = h.compute_state()
            self.events.append(HealthEvent(now, robot_id, old_state, h.state, fault,
                                           "cleared by operator"))
        return ok, msg

    def summary(self) -> dict[str, int]:
        """How many robots are in each state, plus the total."""
        counts = {state.value: 0 for state in HealthState}
        for h in self.robots.values():
            counts[h.state.value] += 1
        counts["total"] = len(self.robots)
        return counts
