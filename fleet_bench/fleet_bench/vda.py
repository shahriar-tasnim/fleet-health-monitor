"""Telemetry tap: what an outside monitor is allowed to see. No ROS imports, ever.

Every record has the shape of a VDA 5050 v2.1 `state` message, the status any compliant
vehicle sends its fleet manager: pose, velocity, driving, paused, battery, errors and
safetyState. A monitor under test reads only these records.

Deliberately left out, because a third-party monitor would not have them: `blocked_by`
(which robot it waits for), merge-zone claims, planned routes and `route_remaining_m`.
Those go to the privileged stream (`privileged_record`), which only the labeller reads.

The simulated robots report no fault codes of their own (a real AGV might), so `errors`
stays empty and an E-stop shows only in safetyState. Velocity is estimated from the last two
poses, as a fleet manager would do for a vehicle that does not report it.
"""
import json
import math

VDA_VERSION = "2.1.0"
MANUFACTURER = "fleet-health-monitor-sim"


def state_record(robot_id, t, header_id, x, y, theta, vx, vy, omega, battery_pct,
                 driving, estop, errors=()):
    """One VDA 5050 v2.1-shaped state message as a plain dict. `t` is seconds (sim clock)."""
    return {
        "headerId": header_id,
        "timestamp": round(float(t), 3),
        "version": VDA_VERSION,
        "manufacturer": MANUFACTURER,
        "serialNumber": robot_id,
        "orderId": "",
        "lastNodeId": "",
        "driving": bool(driving),
        "paused": False,
        "operatingMode": "AUTOMATIC",
        "agvPosition": {"x": round(x, 4), "y": round(y, 4), "theta": round(theta, 4),
                        "mapId": "floor", "positionInitialized": True},
        "velocity": {"vx": round(vx, 4), "vy": round(vy, 4), "omega": round(omega, 4)},
        "batteryState": {"batteryCharge": round(float(battery_pct), 1), "charging": False},
        "errors": [dict(e) for e in errors],
        "safetyState": {"eStop": "MANUAL" if estop else "NONE", "fieldViolation": False},
    }


def privileged_record(robot_id, t, blocked_by, route_remaining_m, estop, x=None, y=None):
    """Ground-truth side channel for the labeller. Never give this to a monitor."""
    return {"t": round(float(t), 3), "robot": robot_id, "blocked_by": blocked_by or "",
            "route_remaining_m": round(float(route_remaining_m), 3), "estop": bool(estop),
            "x": None if x is None else round(x, 4), "y": None if y is None else round(y, 4)}


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class TelemetryTap:
    """Turns pose and heartbeat updates into VDA-shaped state records, one per heartbeat."""

    def __init__(self):
        self.pose = {}          # robot -> (t, x, y, theta)
        self.vel = {}           # robot -> (vx, vy, omega)
        self.header = {}        # robot -> last headerId

    def on_pose(self, robot_id, t, x, y, theta):
        prev = self.pose.get(robot_id)
        if prev is not None and t > prev[0]:
            dt = t - prev[0]
            self.vel[robot_id] = ((x - prev[1]) / dt, (y - prev[2]) / dt,
                                  _wrap(theta - prev[3]) / dt)
        self.pose[robot_id] = (t, x, y, theta)

    def on_heartbeat(self, robot_id, t, battery_pct, motion_commanded, estop):
        """The state record for this heartbeat, or None before the robot's first pose."""
        pose = self.pose.get(robot_id)
        if pose is None:
            return None
        vx, vy, omega = self.vel.get(robot_id, (0.0, 0.0, 0.0))
        self.header[robot_id] = self.header.get(robot_id, -1) + 1
        return state_record(robot_id, t, self.header[robot_id], pose[1], pose[2], pose[3],
                            vx, vy, omega, battery_pct, motion_commanded, estop)


class JsonlWriter:
    """Append one JSON object per line; flushes every write so a crashed run keeps its data."""

    def __init__(self, path):
        self.f = open(path, "a", encoding="utf-8")  # noqa: SIM115 (kept open for the run)

    def write(self, obj):
        self.f.write(json.dumps(obj, separators=(",", ":")) + "\n")
        self.f.flush()

    def close(self):
        self.f.close()


def read_jsonl(path):
    with open(path, encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]
