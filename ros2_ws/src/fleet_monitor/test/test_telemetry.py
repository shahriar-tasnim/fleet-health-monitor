import json

import pytest
from fleet_core import FaultType, FleetMonitor, Heartbeat

from fleet_monitor import telemetry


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
    assert f'fault_events_total{{fault="ESTOP"}} 1.0' in text and raised >= 2
    assert FaultType.LOW_BATTERY.value in text
