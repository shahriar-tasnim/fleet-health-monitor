"""Send the monitor's view of the fleet to Prometheus (pull) and MQTT (push).

Prometheus scrapes http://<host>:8000/metrics:
    fleet_robots{state}            robots in each health state
    robot_state{robot}             0 UNKNOWN, 1 HEALTHY, 2 DEGRADED, 3 FAULTED, 4 OFFLINE
    robot_battery_pct{robot}       last reported battery
    robot_x_m{robot}, robot_y_m{robot}, robot_yaw_rad{robot}
                                   last pose on the floor (from /fleet/pose, updated at 2 Hz)
    fault_events_total{fault,zone} faults raised since the monitor started, by where the robot
                                   was (fleet_sim.factory_map.zone)
    fleet_layout_info{layout}      1 for the warehouse layout the fleet is running on
    jam_events_total{zone}         traffic jams (JAM raised) since the monitor started
    robot_blocked_s{robot}         how long it has been waiting for another robot right now
    robot_blocked_seconds_total{robot}
                                   seconds spent waiting for other robots since the start

MQTT gets one retained JSON message per robot on fleet/<robot_id>/state every second, and
every health change on fleet/events.

Both are optional: if the library is missing, the port is taken or there is no broker,
the monitor logs a warning and carries on.
"""
import json
import math

STATE_CODE = {"UNKNOWN": 0, "HEALTHY": 1, "DEGRADED": 2, "FAULTED": 3, "OFFLINE": 4}


def fleet_rows(monitor):
    """One plain dict per robot, from a fleet_core.FleetMonitor."""
    rows = []
    for robot_id, h in sorted(monitor.robots.items()):
        hb = h.last_heartbeat
        rows.append({
            "robot": robot_id,
            "state": h.state.value,
            "battery_pct": None if hb is None else round(float(hb.battery_pct), 1),
            "active_faults": sorted(f.value for f in h.active_faults),
            "latched_faults": sorted(f.value for f in h.latched_faults),
            "blocked_s": round(h.blocked_s(), 1),
        })
    return rows


def state_counts(rows):
    counts = {state: 0 for state in STATE_CODE}
    for row in rows:
        counts[row["state"]] += 1
    return counts


def yaw_from_quaternion(w, x, y, z):
    """Heading in radians (rotation about the vertical axis) from a unit quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def pose_from_msg(msg):
    """(robot_id, x, y, yaw) from a geometry_msgs PoseStamped whose frame_id is the robot id."""
    p, q = msg.pose.position, msg.pose.orientation
    return msg.header.frame_id, p.x, p.y, yaw_from_quaternion(q.w, q.x, q.y, q.z)


def state_message(row, now):
    """(topic, payload) for one robot's MQTT state message."""
    return f"fleet/{row['robot']}/state", json.dumps(dict(row, stamp=round(now, 3)))


def event_message(event, now, zone=None):
    """(topic, payload) for a fleet_core HealthEvent."""
    return "fleet/events", json.dumps({
        "robot": event.robot_id, "old_state": event.old_state.value,
        "new_state": event.new_state.value,
        "fault": event.fault.value if event.fault else None,
        "detail": event.detail, "zone": zone, "stamp": round(now, 3)})


class MetricsExporter:
    """Prometheus gauges and a counter, served over HTTP on `port`."""

    def __init__(self, port=None, zones=("UNKNOWN",), layout=""):
        from prometheus_client import CollectorRegistry, Counter, Gauge, start_http_server
        self.registry = CollectorRegistry()
        self.fleet = Gauge("fleet_robots", "Robots in each health state", ["state"],
                           registry=self.registry)
        self.state = Gauge("robot_state", "0 UNKNOWN, 1 HEALTHY, 2 DEGRADED, 3 FAULTED, 4 OFFLINE",
                           ["robot"], registry=self.registry)
        self.battery = Gauge("robot_battery_pct", "Last reported battery level", ["robot"],
                             registry=self.registry)
        self.x = Gauge("robot_x_m", "Robot position on the floor, x (m)", ["robot"],
                       registry=self.registry)
        self.y = Gauge("robot_y_m", "Robot position on the floor, y (m)", ["robot"],
                       registry=self.registry)
        self.yaw = Gauge("robot_yaw_rad", "Robot heading, anticlockwise from +x (rad)", ["robot"],
                         registry=self.registry)
        if layout:                        # the floor map draws this layout
            Gauge("fleet_layout_info", "The warehouse layout the fleet runs on", ["layout"],
                  registry=self.registry).labels(layout=layout).set(1)
        self.faults = Counter("fault_events", "Faults raised since the monitor started",
                              ["fault", "zone"], registry=self.registry)
        # Show zeros from the start, so increase() sees the first fault in every zone.
        self.jams = Counter("jam_events", "Traffic jams (JAM raised) since the monitor started",
                            ["zone"], registry=self.registry)
        self.blocked = Gauge("robot_blocked_s", "How long it has been waiting for another "
                             "robot right now (s)", ["robot"], registry=self.registry)
        self.blocked_total = Counter("robot_blocked_seconds", "Seconds spent waiting for "
                                     "other robots", ["robot"], registry=self.registry)
        self.last_blocked = {}            # robot -> blocked_s at the last update
        for fault in ("HEARTBEAT_TIMEOUT", "SENSOR_FREEZE", "MOTOR_STALL", "LOW_BATTERY", "ESTOP",
                      "NO_PROGRESS", "JAM"):
            for zone in zones:
                self.faults.labels(fault=fault, zone=zone)
        for zone in zones:
            self.jams.labels(zone=zone)
        if port:
            start_http_server(port, registry=self.registry)

    def update(self, rows):
        for state, n in state_counts(rows).items():
            self.fleet.labels(state=state).set(n)
        for row in rows:
            self.state.labels(robot=row["robot"]).set(STATE_CODE[row["state"]])
            if row["battery_pct"] is not None:
                self.battery.labels(robot=row["robot"]).set(row["battery_pct"])
            blocked = row.get("blocked_s", 0.0)
            self.blocked.labels(robot=row["robot"]).set(blocked)
            before = self.last_blocked.get(row["robot"], 0.0)
            # Still the same wait: count the time since the last update; a new wait: all of it.
            self.blocked_total.labels(robot=row["robot"]).inc(
                blocked - before if blocked >= before else blocked)
            self.last_blocked[row["robot"]] = blocked

    def update_poses(self, poses):
        """poses: {robot_id: (x, y, yaw)}."""
        for robot, (x, y, yaw) in poses.items():
            self.x.labels(robot=robot).set(round(x, 3))
            self.y.labels(robot=robot).set(round(y, 3))
            self.yaw.labels(robot=robot).set(round(yaw, 3))

    def count_event(self, event, zone="UNKNOWN"):
        if event.fault is not None and event.detail == "raised":
            self.faults.labels(fault=event.fault.value, zone=zone).inc()
            if event.fault.value == "JAM":
                self.jams.labels(zone=zone).inc()

    def text(self):
        from prometheus_client import generate_latest
        return generate_latest(self.registry).decode()


class MqttPublisher:
    """Publishes to a broker in the background; reconnects on its own if the broker restarts."""

    def __init__(self, host, port=1883):
        import paho.mqtt.client as mqtt
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="fleet_monitor")
        self.client.connect_async(host, port)
        self.client.loop_start()

    def publish(self, topic, payload, retain=False):
        self.client.publish(topic, payload, qos=0, retain=retain)   # dropped if not connected

    def close(self):
        self.client.loop_stop()
        self.client.disconnect()
