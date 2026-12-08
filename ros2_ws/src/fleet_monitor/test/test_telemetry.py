import json
import math
from types import SimpleNamespace

import pytest
from fleet_monitor import telemetry

from fleet_core import FaultType, FleetMonitor, Heartbeat


def fleet():
    mon = FleetMonitor()
    mon.ingest(Heartbeat("r1", stamp=0.0, battery_pct=80.0, sensor_value=1.0,
                         motion_commanded=False, encoder_ticks=0, estop=False), now=0.0)
    mon.ingest(Heartbeat("r2", stamp=0.0, battery_pct=10.0, sensor_value=1.0,
                         motion_commanded=False, encoder_ticks=0, estop=True), now=0.0)
    events = mon.evaluate(now=0.1)
    return mon, events


def test_rows_and_counts():
    mon, _ = fleet()
    rows = telemetry.fleet_rows(mon)
    assert [r["state"] for r in rows] == ["HEALTHY", "FAULTED"]
    assert rows[1]["battery_pct"] == 10.0 and "ESTOP" in rows[1]["latched_faults"]
    assert telemetry.state_counts(rows)["FAULTED"] == 1


def test_mqtt_messages_are_json_per_robot():
    mon, events = fleet()
    topic, payload = telemetry.state_message(telemetry.fleet_rows(mon)[0], now=5.0)
    assert topic == "fleet/r1/state" and json.loads(payload)["state"] == "HEALTHY"
    topic, payload = telemetry.event_message(events[-1], now=5.0)
    assert topic == "fleet/events" and json.loads(payload)["robot"] == "r2"
    _, payload = telemetry.event_message(events[-1], now=5.0, zone="PACK-2")
    assert json.loads(payload)["zone"] == "PACK-2"


def pose_msg(robot, x, y, yaw):
    """A stand-in for geometry_msgs PoseStamped (same attribute names)."""
    q = SimpleNamespace(w=math.cos(yaw / 2), x=0.0, y=0.0, z=math.sin(yaw / 2))
    return SimpleNamespace(header=SimpleNamespace(frame_id=robot),
                           pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.1),
                                                orientation=q))


@pytest.mark.parametrize("yaw", [0.0, 0.5, math.pi / 2, -2.0, 3.0])
def test_pose_from_msg(yaw):
    robot, x, y, got = telemetry.pose_from_msg(pose_msg("r4", 1.5, -2.2, yaw))
    assert (robot, x, y) == ("r4", 1.5, -2.2)
    assert got == pytest.approx(yaw)


def test_prometheus_metrics():
    pytest.importorskip("prometheus_client")
    mon, events = fleet()
    exporter = telemetry.MetricsExporter(port=None)      # no HTTP server in tests
    exporter.update(telemetry.fleet_rows(mon))
    for event in events:
        exporter.count_event(event)
    text = exporter.text()
    assert 'fleet_robots{state="FAULTED"} 1.0' in text
    assert 'robot_state{robot="r2"} 3.0' in text
    assert 'robot_battery_pct{robot="r1"} 80.0' in text
    raised = sum(e.fault is not None and e.detail == "raised" for e in events)
    assert 'fault_events_total{fault="ESTOP",zone="UNKNOWN"} 1.0' in text and raised >= 2
    assert FaultType.LOW_BATTERY.value in text


def test_pose_gauges():
    pytest.importorskip("prometheus_client")
    exporter = telemetry.MetricsExporter(port=None)
    exporter.update_poses({"r1": (1.23456, -2.2, 0.5), "r2": (-6.2, 0.0, -math.pi / 2)})
    text = exporter.text()
    assert 'robot_x_m{robot="r1"} 1.235' in text and 'robot_y_m{robot="r1"} -2.2' in text
    assert 'robot_yaw_rad{robot="r2"} -1.571' in text
    exporter.update_poses({"r1": (2.0, -2.2, 0.5)})        # moved: the gauge follows
    assert 'robot_x_m{robot="r1"} 2.0' in exporter.text()


def test_faults_are_counted_by_zone():
    pytest.importorskip("prometheus_client")
    _, events = fleet()
    exporter = telemetry.MetricsExporter(port=None, zones=["PACK-2", "UNKNOWN"])
    text = exporter.text()          # every fault x zone starts at 0, so increase() sees the first
    assert 'fault_events_total{fault="ESTOP",zone="PACK-2"} 0.0' in text
    for event in events:
        exporter.count_event(event, zone="PACK-2")
    text = exporter.text()
    assert 'fault_events_total{fault="ESTOP",zone="PACK-2"} 1.0' in text
    assert 'fault_events_total{fault="ESTOP",zone="UNKNOWN"} 0.0' in text


def test_jams_and_waiting_time_are_exported():
    pytest.importorskip("prometheus_client")
    from fleet_core.monitor import HealthEvent

    from fleet_core import HealthState
    exporter = telemetry.MetricsExporter(port=None, zones=["CNC-2", "UNKNOWN"])
    assert 'jam_events_total{zone="CNC-2"} 0.0' in exporter.text()
    jam = HealthEvent(5.0, "r3", HealthState.HEALTHY, HealthState.DEGRADED, FaultType.JAM,
                      "raised")
    exporter.count_event(jam, zone="CNC-2")
    for blocked in (2.0, 4.5, 0.0, 1.0):                 # one wait of 4.5 s, then a new one
        exporter.update([{"robot": "r5", "state": "HEALTHY", "battery_pct": 50.0,
                          "blocked_s": blocked}])
    text = exporter.text()
    assert 'jam_events_total{zone="CNC-2"} 1.0' in text
    assert 'fault_events_total{fault="JAM",zone="CNC-2"} 1.0' in text
    assert 'robot_blocked_s{robot="r5"} 1.0' in text
    assert 'robot_blocked_seconds_total{robot="r5"} 5.5' in text


def test_rows_say_how_long_a_robot_has_been_waiting():
    mon = FleetMonitor()
    for t, who in ((0.0, ""), (1.0, "r2"), (4.0, "r2")):
        mon.ingest(Heartbeat("r1", t, 80.0, t, False, 0, False, 5.0, who), now=t)
    assert telemetry.fleet_rows(mon)[0]["blocked_s"] == 3.0
