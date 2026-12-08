"""Where alerts go. None of these needs an account, an email address or a phone number.

    NtfyChannel     an ntfy server: the self-hosted one in the telemetry stack (nothing leaves
                    the machine), or optionally public ntfy.sh with a long random topic.
                    Subscribe in a browser or the ntfy phone app; alerts carry an "Ack" button.
    DesktopChannel  a desktop notification on this computer (notify-send); urgent ones stay up.

Each channel has send(notification) and never raises: a channel that is down is logged once
(until it works again) and the others still get the alert. No ROS here, so they are easy to
test with a fake transport.
"""
import json
import shutil
import subprocess
import urllib.error
import urllib.request

# ntfy tags become emoji in the app.
TAGS = {"alert": ["rotating_light"], "escalation": ["rotating_light", "sos"],
        "warnings": ["warning"], "resolved": ["white_check_mark"]}


def http_post(url, body, timeout_s=3.0):
    """POST JSON; returns the HTTP status. Raises OSError (URLError) if unreachable."""
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return resp.status


class Channel:
    name = "channel"

    def __init__(self, log=print):
        self.log = log
        self._failing = False

    def send(self, notification):
        try:
            self._send(notification)
        except (OSError, ValueError, subprocess.SubprocessError) as e:
            if not self._failing:
                self.log(f"alerts: {self.name} not reachable ({e}); will keep trying")
            self._failing = True
            return False
        if self._failing:
            self.log(f"alerts: {self.name} works again")
        self._failing = False
        return True

    def _send(self, notification):
        raise NotImplementedError


class NtfyChannel(Channel):
    """Publish to topic on an ntfy server (JSON publishing, POST to the server root).

    ack_base: the alerts node's address as the subscriber's device can reach it, e.g.
    http://192.168.1.20:8002; the Ack button posts to <ack_base>/alerts/<id>/ack. Empty: no
    Ack button.
    """

    def __init__(self, server, topic, ack_base="", name="ntfy", post=http_post, log=print):
        super().__init__(log)
        self.server, self.topic, self.ack_base = server.rstrip("/"), topic, ack_base.rstrip("/")
        self.name, self.post = name, post

    def body(self, n):
        body = {"topic": self.topic, "title": n.title, "message": n.message,
                "priority": n.priority, "tags": TAGS.get(n.kind, [])}
        a = n.alert
        actions = []
        if a is not None and n.ackable and self.ack_base:
            actions.append({"action": "http", "label": "Ack", "method": "POST",
                            "url": f"{self.ack_base}/alerts/{a.id}/ack?by=ntfy",
                            "clear": True})
        if a is not None and n.kind != "warnings":
            body["click"] = a.runbook
            actions.append({"action": "view", "label": "Runbook", "url": a.runbook})
        if actions:
            body["actions"] = actions
        return body

    def _send(self, n):
        status = self.post(self.server, self.body(n))
        if status >= 300:
            raise OSError(f"HTTP {status}")


class DesktopChannel(Channel):
    """notify-send on this computer. Escalations are critical (they stay until clicked)."""
    name = "desktop"

    def __init__(self, run=subprocess.run, which=shutil.which, log=print):
        super().__init__(log)
        self.run = run
        self.available = which("notify-send") is not None
        if not self.available:
            log("alerts: notify-send not found, desktop notifications off "
                "(sudo apt install libnotify-bin)")

    def command(self, n):
        urgency = "critical" if n.urgent else "normal" if n.priority >= 3 else "low"
        return ["notify-send", "--app-name=Fleet monitor", f"--urgency={urgency}",
                "--icon=" + ("dialog-error" if n.priority >= 4 else "dialog-information"),
                n.title, n.message]

    def send(self, n):
        if not self.available:
            return False
        return super().send(n)

    def _send(self, n):
        self.run(self.command(n), check=True, timeout=5, capture_output=True)
