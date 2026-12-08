"""The fleet_alerts node in-process: events in, notifications out, the HTTP API (ack,
metrics), with a fake channel and no network beyond localhost."""
import json
import time
import urllib.error
import urllib.request

import pytest
import rclpy
from fleet_interfaces.msg import HealthEvent
from fleet_monitor.alerts_node import AlertsNode, metrics_text


class FakeChannel:
    name = "fake"

    def __init__(self):
        self.sent = []

    def send(self, n):
        self.sent.append(n)
        return True


@pytest.fixture
def node():
    rclpy.init(args=["--ros-args", "-p", "port:=0", "-p", "layout:=narrow_aisle",
                     "-p", "escalate_after_s:=0.5", "-p", "repeat_s:=0.5",
                     "-p", "bind:=127.0.0.1", "-p", "ack_base:=http://127.0.0.1:1"])
    channel = FakeChannel()
    n = AlertsNode(channels=[channel])
    n.fake = channel
    n.base = f"http://127.0.0.1:{n.server.server_address[1]}"
    yield n
    n.server.shutdown()
    n.destroy_node()
    rclpy.shutdown()


def event(robot, fault, detail, zone="A4-N"):
    m = HealthEvent()
    m.robot_id, m.fault, m.detail, m.zone = robot, fault, detail, zone
    return m


def wait_for(predicate, timeout_s=3.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def post(url):
    req = urllib.request.Request(url, data=b"", method="POST")
    with urllib.request.urlopen(req, timeout=2) as r:
        return json.load(r)


def get(url):
    with urllib.request.urlopen(url, timeout=2) as r:
        return r.read().decode()


def test_estop_alerts_then_escalates_until_acked_then_resolves(node):
    node.on_event(event("r4", "ESTOP", "raised"))
    assert wait_for(lambda: len(node.fake.sent) == 1)
    a = node.fake.sent[0].alert
    assert (a.robot, a.zone, a.layout) == ("r4", "A4-N", "narrow_aisle")
    alerts = json.loads(get(node.base + "/alerts"))["active"]
    assert [x["robot"] for x in alerts] == ["r4"] and not alerts[0]["acked"]
    metrics = get(node.base + "/metrics")
    assert 'fleet_alert_unacked{id="1",robot="r4",fault="ESTOP"' in metrics
    time.sleep(0.6)
    node.on_tick()
    assert wait_for(lambda: len(node.fake.sent) == 2)
    assert node.fake.sent[1].kind == "escalation" and node.fake.sent[1].urgent
    reply = post(node.base + f"/alerts/{a.id}/ack?by=ntfy")
    assert reply["ok"] and "acknowledged r4 ESTOP" in reply["message"]
    time.sleep(0.6)
    node.on_tick()
    time.sleep(0.1)
    assert len(node.fake.sent) == 2                              # no more escalation
    assert "fleet_alert_unacked{" not in get(node.base + "/metrics")
    node.on_event(event("r4", "ESTOP", "cleared by operator"))
    assert wait_for(lambda: len(node.fake.sent) == 3)
    assert node.fake.sent[2].kind == "resolved"
    assert json.loads(get(node.base + "/alerts"))["active"] == []
    assert 'fleet_alerts_sent_total{kind="escalation"} 1' in get(node.base + "/metrics")


def test_ack_by_robot_and_bad_requests(node):
    node.on_event(event("r2", "MOTOR_STALL", "raised"))
    node.on_event(event("r2", "HEARTBEAT_TIMEOUT", "raised"))
    assert "2 alert(s) of r2" in post(node.base + "/alerts/ack?robot=r2&by=grafana")["message"]
    with pytest.raises(urllib.error.HTTPError) as e:
        post(node.base + "/alerts/99/ack")
    assert e.value.code == 404
    with pytest.raises(urllib.error.HTTPError):
        get(node.base + "/nothing")


def test_cors_preflight_for_the_ntfy_web_app(node):
    req = urllib.request.Request(node.base + "/alerts/1/ack", method="OPTIONS")
    with urllib.request.urlopen(req, timeout=2) as r:
        assert r.status == 204 and r.headers["Access-Control-Allow-Origin"] == "*"


def test_metrics_text_escapes_labels():
    from fleet_core.alerts import AlertManager
    am = AlertManager()
    am.on_event("r1", "ESTOP", "raised", 5.0, zone='odd "zone"')
    text = metrics_text(am, {"alert": 1})
    assert 'zone="odd \\"zone\\""' in text and text.endswith("\n")
    assert 'fleet_alerts_sent_total{kind="alert"} 1' in text
