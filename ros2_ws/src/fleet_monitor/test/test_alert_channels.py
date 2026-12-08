"""Alert channels with fake transports: what ntfy and the desktop get, and failures."""
import subprocess

from fleet_core.alerts import AlertManager
from fleet_monitor.alert_channels import DesktopChannel, NtfyChannel


def notifications():
    am = AlertManager(escalate_after_s=60, batch_s=10, clock=lambda t: f"t{t:g}")
    alert = am.on_event("r4", "ESTOP", "raised", 0, zone="PACK-2", layout="factory_loop")[0]
    escalation = am.tick(60)[0]
    resolved = am.on_event("r4", "ESTOP", "cleared by operator", 70)[0]
    am.on_event("r1", "LOW_BATTERY", "raised", 80)
    warnings = am.tick(90)[0]
    return alert, escalation, resolved, warnings


class FakePost:
    def __init__(self, status=200, error=None):
        self.calls, self.status, self.error = [], status, error

    def __call__(self, url, body):
        self.calls.append((url, body))
        if self.error:
            raise self.error
        return self.status


def test_ntfy_alert_has_priority_ack_button_and_runbook():
    alert, *_ = notifications()
    post = FakePost()
    ch = NtfyChannel("http://localhost:8090/", "fleet-alerts", "http://192.168.1.5:8002", post=post)
    assert ch.send(alert)
    url, body = post.calls[0]
    assert url == "http://localhost:8090"
    assert body["topic"] == "fleet-alerts" and body["priority"] == 4
    assert body["title"] == "r4: emergency stop pressed" and "PACK-2" in body["message"]
    ack, runbook = body["actions"]
    assert ack == {"action": "http", "label": "Ack", "method": "POST", "clear": True,
                   "url": f"http://192.168.1.5:8002/alerts/{alert.alert.id}/ack?by=ntfy"}
    assert runbook["action"] == "view" and runbook["url"].endswith("/estop.md")
    assert body["click"] == runbook["url"]


def test_ntfy_escalation_is_max_priority_and_resolved_has_no_ack():
    _, escalation, resolved, warnings = notifications()
    ch = NtfyChannel("http://n", "t", "http://a:8002", post=FakePost())
    assert ch.body(escalation)["priority"] == 5
    assert "sos" in ch.body(escalation)["tags"]
    assert [a["label"] for a in ch.body(resolved)["actions"]] == ["Runbook"]
    assert ch.body(resolved)["priority"] == 2
    assert "actions" not in ch.body(warnings)                   # several robots: no buttons


def test_ntfy_without_ack_base_has_no_ack_button():
    alert, *_ = notifications()
    body = NtfyChannel("http://n", "t", "", post=FakePost()).body(alert)
    assert [a["label"] for a in body["actions"]] == ["Runbook"]


def test_a_channel_that_is_down_is_logged_once_and_never_raises():
    alert, escalation, *_ = notifications()
    logs = []
    post = FakePost(error=OSError("connection refused"))
    ch = NtfyChannel("http://n", "t", post=post, log=logs.append)
    assert not ch.send(alert) and not ch.send(escalation)
    assert len(logs) == 1 and "not reachable" in logs[0]
    post.error = None
    assert ch.send(alert) and logs[-1] == "alerts: ntfy works again"
    assert not NtfyChannel("http://n", "t", post=FakePost(status=500), log=logs.append).send(alert)


def test_desktop_escalation_is_critical_urgency():
    alert, escalation, resolved, _ = notifications()
    runs = []
    ch = DesktopChannel(run=lambda cmd, **kw: runs.append(cmd), which=lambda name: "/usr/bin/x")
    assert ch.send(alert) and ch.send(escalation) and ch.send(resolved)
    assert runs[0][:3] == ["notify-send", "--app-name=Fleet monitor", "--urgency=normal"]
    assert runs[1][2] == "--urgency=critical"
    assert runs[2][2] == "--urgency=low"
    assert runs[0][-2] == "r4: emergency stop pressed"


def test_desktop_without_notify_send_is_off():
    logs = []
    ch = DesktopChannel(run=None, which=lambda name: None, log=logs.append)
    assert not ch.send(notifications()[0]) and "notify-send not found" in logs[0]


def test_desktop_failure_does_not_raise():
    def fail(cmd, **kw):
        raise subprocess.CalledProcessError(1, cmd)
    ch = DesktopChannel(run=fail, which=lambda name: "/usr/bin/x", log=lambda m: None)
    assert not ch.send(notifications()[0])
