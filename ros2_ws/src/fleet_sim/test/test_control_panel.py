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


def fake_alerts_service():
    """A stand-in for fleet_alerts' HTTP API on a free localhost port."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    acked = []

    class Handler(BaseHTTPRequestHandler):
        def reply(self, code, body):
            data = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            self.reply(200, {"active": [{"id": 1, "robot": "r4", "fault": "ESTOP"}]})

        def do_POST(self):
            acked.append(self.path)
            if self.path.startswith("/alerts/1/"):
                self.reply(200, {"ok": True, "message": "acknowledged r4 ESTOP (alert 1)"})
            else:
                self.reply(404, {"ok": False, "message": "no alert 7"})

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, f"http://127.0.0.1:{server.server_address[1]}", acked


def test_alerts_and_ack_go_to_fleet_alerts():
    server, url, acked = fake_alerts_service()
    try:
        p = SimpleNamespace(alerts_url=url)
        assert ControlPanel.alerts(p) == [{"id": 1, "robot": "r4", "fault": "ESTOP"}]
        assert ControlPanel.ack_alert(p, 1) == "acknowledged r4 ESTOP (alert 1)"
        assert acked == ["/alerts/1/ack?by=grafana"]
        assert ControlPanel.ack_alert(p, 7) == "no alert 7"
    finally:
        server.shutdown()


def test_alerts_when_fleet_alerts_is_off_or_down():
    assert ControlPanel.alerts(SimpleNamespace(alerts_url="")) is None
    assert ControlPanel.ack_alert(SimpleNamespace(alerts_url=""), 1) == "alerts are off"
    down = SimpleNamespace(alerts_url="http://127.0.0.1:9")
    assert ControlPanel.alerts(down) is None
    assert "not reachable" in ControlPanel.ack_alert(down, 1)
