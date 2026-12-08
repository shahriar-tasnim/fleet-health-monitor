import json
import threading
from types import SimpleNamespace

from fleet_sim.control_panel import ControlPanel, describe_job, robot_rows
from fleet_sim.layout_switch import SET_TOPIC


def job(state, destination="", cargo="", battery=80.4):
    return SimpleNamespace(state=state, destination=destination, cargo=cargo, battery_pct=battery)


def test_job_text_reads_like_a_sentence():
    assert describe_job(None) == ""
    assert describe_job(job("idle")) == "idle"
    assert describe_job(job("to_dropoff", "SHIP", "packed order")) == "carrying packed order -> SHIP"
    assert describe_job(job("charging", "PAD-2")) == "charging at PAD-2"


def test_rows_merge_health_and_jobs_in_robot_order():
    health = {"r10": SimpleNamespace(state="FAULTED", active_faults=["ESTOP"], latched_faults=["ESTOP"]),
              "r2": SimpleNamespace(state="HEALTHY", active_faults=[], latched_faults=[])}
    rows = robot_rows(health, {"r2": job("idle"), "r3": job("idle", battery=49.6)}, {"r10": {"ESTOP"}})
    assert [r["robot"] for r in rows] == ["r2", "r3", "r10"]
    assert rows[1]["state"] == "UNKNOWN" and rows[1]["battery"] == 50   # job seen, no health yet
    assert rows[2]["injected"] == ["ESTOP"] and rows[2]["job"] == "" and rows[2]["battery"] is None


class FakeMqtt:
    def __init__(self, connected=True):
        self.connected, self.sent = connected, []

    def is_connected(self):
        return self.connected

    def publish(self, topic, payload, qos=0):
        self.sent.append((topic, json.loads(payload)))


def panel(service_state="running", connected=True):
    """Just enough of a ControlPanel for its layout methods (no ROS node)."""
    p = SimpleNamespace(layout="factory_loop", lock=threading.Lock(), mqtt=FakeMqtt(connected),
                        layout_service={"state": service_state, "layout": "factory_loop"}
                        if service_state else None)
    p.layout_info = lambda: ControlPanel.layout_info(p)
    return p


def test_layout_info_lists_every_layout_and_the_service():
    info = ControlPanel.layout_info(panel())
    assert info["active"] == "factory_loop" and info["names"][0] == "factory_loop"
    assert info["titles"]["narrow_aisle"] == "Narrow aisle"
    assert info["service"] and info["service_state"] == "running"
    assert not ControlPanel.layout_info(panel(service_state=None))["service"]


def test_request_layout_asks_fleet_layout_over_mqtt():
    p = panel()
    assert ControlPanel.request_layout(p, "cross_dock").startswith("switching to cross_dock")
    assert p.mqtt.sent == [(SET_TOPIC, {"layout": "cross_dock"})]


def test_request_layout_refuses_when_it_cannot_switch():
    assert ControlPanel.request_layout(panel(), "factory_loop") == "already on factory_loop"
    assert ControlPanel.request_layout(panel(), "moon_base") == "unknown layout moon_base"
    assert "no MQTT broker" in ControlPanel.request_layout(panel(connected=False), "cross_dock")
    p = panel(service_state=None)
    assert "fleet_layout service is not running" in ControlPanel.request_layout(p, "cross_dock")
    assert p.mqtt.sent == []
