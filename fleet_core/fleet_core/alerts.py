"""Alerts: which health events tell a person, when to tell them again, and when to stop.

No ROS, no network: AlertManager takes events and the time, and returns Notifications for
channels (ntfy, desktop, ...) to send. Time is always passed in, so tests need no clock.

    critical  ESTOP, MOTOR_STALL, HEARTBEAT_TIMEOUT (robot OFFLINE), JAM: sent at once. If nobody
              acknowledges it within escalate_after_s, it is sent again at the most urgent
              priority, then every repeat_s, at most max_escalations times.
    warning   LOW_BATTERY, SENSOR_FREEZE, NO_PROGRESS: collected for batch_s and sent as one message,
              never escalated.

The same fault on the same robot is one alert while it lasts (deduplicated). A warning that
comes back within reraise_quiet_s of its last message reopens the alert without a new message
(rate limit for flapping warnings, such as a battery hovering at the threshold); a critical
fault always alerts again. When the fault clears, a "resolved" message goes out
(for warnings only if the warning was already sent). Acknowledging stops escalation; the alert
stays active until the fault clears.
"""
from dataclasses import dataclass, field

CRITICAL = "critical"
WARNING = "warning"

SEVERITY = {
    "ESTOP": CRITICAL,
    "MOTOR_STALL": CRITICAL,
    "HEARTBEAT_TIMEOUT": CRITICAL,
    "JAM": CRITICAL,
    "LOW_BATTERY": WARNING,
    "SENSOR_FREEZE": WARNING,
    "NO_PROGRESS": WARNING,
}

# What the fault means, in words a person reads on a phone.
DESCRIPTION = {
    "ESTOP": "emergency stop pressed",
    "MOTOR_STALL": "motor stalled",
    "HEARTBEAT_TIMEOUT": "robot offline (no heartbeat)",
    "LOW_BATTERY": "battery low",
    "SENSOR_FREEZE": "sensor frozen",
    "JAM": "traffic jam: robots stuck behind it",
    "NO_PROGRESS": "not getting closer to its destination",
}

# ntfy priorities: 1 min, 2 low, 3 default, 4 high, 5 max/urgent.
PRIORITY = {"alert": 4, "escalation": 5, "warnings": 3, "resolved": 2}

RUNBOOK_BASE = "https://github.com/shahriar-tasnim/fleet-health-monitor/blob/main/docs/runbooks"


def _duration(seconds: float) -> str:
    """Human wait time: "45 s" under two minutes, otherwise "5 min"."""
    if seconds < 120:
        return f"{seconds:.0f} s"
    return f"{seconds / 60:.0f} min"


def runbook_url(fault, base=RUNBOOK_BASE):
    return f"{base}/{fault.lower()}.md"


@dataclass
class Alert:
    id: int
    robot: str
    fault: str
    severity: str
    zone: str
    layout: str
    raised_at: float
    runbook: str
    last_sent: float | None = None      # when a message about it last went out
    escalations: int = 0
    last_escalated: float | None = None
    acked_at: float | None = None
    acked_by: str = ""
    resolved_at: float | None = None

    @property
    def key(self):
        return self.robot, self.fault

    @property
    def active(self):
        return self.resolved_at is None

    @property
    def needs_ack(self):
        return self.active and self.acked_at is None

    def as_dict(self):
        return {"id": self.id, "robot": self.robot, "fault": self.fault,
                "description": DESCRIPTION.get(self.fault, self.fault),
                "severity": self.severity, "zone": self.zone, "layout": self.layout,
                "raised_at": self.raised_at, "runbook": self.runbook,
                "escalations": self.escalations, "acked": self.acked_at is not None,
                "acked_by": self.acked_by}


@dataclass
class Notification:
    """One message for the channels. kind: alert, escalation, warnings or resolved."""
    kind: str
    alerts: list = field(default_factory=list)
    title: str = ""
    message: str = ""
    priority: int = 3
    urgent: bool = False

    @property
    def alert(self):
        return self.alerts[0] if self.alerts else None

    @property
    def ackable(self):
        return self.kind in ("alert", "escalation")


def _clock(t):
    """Seconds since the epoch as HH:MM:SS (local time)."""
    import time
    return time.strftime("%H:%M:%S", time.localtime(t))


def _where(a):
    parts = [p for p in (a.zone if a.zone and a.zone != "UNKNOWN" else "", a.layout) if p]
    return f" at {' / '.join(parts)}" if parts else ""


class AlertManager:
    def __init__(self, escalate_after_s=300.0, repeat_s=300.0, max_escalations=6,
                 batch_s=60.0, reraise_quiet_s=60.0, runbook_base=RUNBOOK_BASE,
                 clock=_clock):
        self.escalate_after_s = escalate_after_s
        self.repeat_s = repeat_s
        self.max_escalations = max_escalations
        self.batch_s = batch_s
        self.reraise_quiet_s = reraise_quiet_s
        self.runbook_base = runbook_base
        self.clock = clock
        self.alerts = {}            # id -> Alert, every alert seen (active and resolved)
        self._open = {}             # (robot, fault) -> active Alert
        self._last = {}             # (robot, fault) -> last Alert, active or not
        self._pending = []          # warnings waiting for the next batch
        self._pending_since = None
        self._next_id = 1

    # ---- events --------------------------------------------------------------------------
    def on_event(self, robot, fault, detail, now, zone="", layout=""):
        """A health event from the monitor. Returns the notifications to send now."""
        if not fault or fault not in SEVERITY:
            return []
        if detail == "raised":
            return self._raise(robot, fault, now, zone, layout)
        if detail.startswith("cleared"):
            return self._resolve(robot, fault, now, detail)
        return []

    def _raise(self, robot, fault, now, zone, layout):
        if (robot, fault) in self._open:
            return []                                   # already alerting: deduplicate
        last = self._last.get((robot, fault))
        if last is not None and last.severity == WARNING and last.last_sent is not None \
                and now - last.last_sent < self.reraise_quiet_s:
            last.resolved_at = None                     # flapping: reopen quietly
            last.zone = zone or last.zone
            self._open[last.key] = last
            return []
        a = Alert(self._next_id, robot, fault, SEVERITY[fault], zone or "", layout or "",
                  now, runbook_url(fault, self.runbook_base))
        self._next_id += 1
        self.alerts[a.id] = a
        self._open[a.key] = self._last[a.key] = a
        if a.severity == CRITICAL:
            a.last_sent = now
            return [self._alert_message(a, "alert")]
        if not self._pending:
            self._pending_since = now
        self._pending.append(a)
        return []

    def _resolve(self, robot, fault, now, detail):
        a = self._open.pop((robot, fault), None)
        if a is None:
            return []
        a.resolved_at = now
        if a in self._pending:                          # never told anyone: drop it
            self._pending.remove(a)
            if not self._pending:
                self._pending_since = None
            return []
        if a.last_sent is None:
            return []
        how = "cleared by operator" if "operator" in detail else "cleared"
        return [Notification(
            "resolved", [a], title=f"Resolved: {robot} {DESCRIPTION.get(fault, fault)}",
            message=f"{robot} {fault} {how}{_where(a)} at {self.clock(now)} "
                    f"(raised {self.clock(a.raised_at)}).",
            priority=PRIORITY["resolved"])]

    # ---- time ----------------------------------------------------------------------------
    def tick(self, now):
        """Call every second or so. Returns escalations and batched warnings that are due."""
        out = []
        for a in list(self._open.values()):
            if a.severity != CRITICAL or not a.needs_ack:
                continue
            if a.escalations >= self.max_escalations:
                continue
            due = a.raised_at + self.escalate_after_s if a.escalations == 0 \
                else a.last_escalated + self.repeat_s
            if now >= due:
                a.escalations += 1
                a.last_escalated = a.last_sent = now
                out.append(self._alert_message(a, "escalation"))
        if self._pending and now - self._pending_since >= self.batch_s:
            out.append(self._warnings_message(now))
        return out

    # ---- acknowledging -------------------------------------------------------------------
    def ack(self, alert_id, now, by="operator"):
        """Acknowledge one alert (stops its escalation). Returns (ok, message)."""
        a = self.alerts.get(alert_id)
        if a is None:
            return False, f"no alert {alert_id}"
        if not a.active:
            return True, f"alert {alert_id} ({a.robot} {a.fault}) is already resolved"
        if a.acked_at is not None:
            return True, f"alert {alert_id} was already acknowledged by {a.acked_by}"
        a.acked_at, a.acked_by = now, by
        return True, f"acknowledged {a.robot} {a.fault} (alert {alert_id})"

    def ack_robot(self, robot, now, by="operator"):
        """Acknowledge every unacknowledged alert of one robot. Returns the ids acknowledged."""
        ids = [a.id for a in self._open.values() if a.robot == robot and a.needs_ack]
        for i in ids:
            self.ack(i, now, by)
        return ids

    # ---- reading -------------------------------------------------------------------------
    def active(self):
        """Active alerts (not resolved), oldest first."""
        return sorted(self._open.values(), key=lambda a: a.raised_at)

    def unacked(self):
        return [a for a in self.active() if a.needs_ack]

    # ---- messages ------------------------------------------------------------------------
    def _alert_message(self, a, kind):
        what = DESCRIPTION.get(a.fault, a.fault)
        if kind == "escalation":
            title = f"STILL UNANSWERED: {a.robot} {what}"
            lead = (f"Not acknowledged for {_duration(a.last_escalated - a.raised_at)} "
                    f"(reminder {a.escalations} of {self.max_escalations}). ")
        else:
            title = f"{a.robot}: {what}"
            lead = ""
        return Notification(
            kind, [a], title=title,
            message=f"{lead}{a.robot} {a.fault}{_where(a)} since {self.clock(a.raised_at)}. "
                    f"Runbook: {a.runbook}",
            priority=PRIORITY[kind], urgent=kind == "escalation")

    def _warnings_message(self, now):
        batch, self._pending, self._pending_since = self._pending, [], None
        for a in batch:
            a.last_sent = now
        lines = [f"{a.robot} {DESCRIPTION.get(a.fault, a.fault)}{_where(a)} "
                 f"since {self.clock(a.raised_at)}" for a in batch]
        title = (f"{batch[0].robot}: {DESCRIPTION.get(batch[0].fault, batch[0].fault)}"
                 if len(batch) == 1 else f"{len(batch)} fleet warnings")
        return Notification("warnings", batch, title=title, message="\n".join(lines),
                            priority=PRIORITY["warnings"])
