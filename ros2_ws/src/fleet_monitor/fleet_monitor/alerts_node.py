"""fleet_alerts: tells a person when a robot breaks down, and keeps telling them until someone
acknowledges it. No account anywhere: alerts go to a self-hosted ntfy server, to desktop
notifications, and to Grafana.

    ros2 run fleet_monitor fleet_alerts                    # usually started by fleet.launch.py

Listens on /fleet/events; the rules (critical vs warning, escalation, batching) are in
fleet_core.alerts. It also serves a small HTTP API on `port` (default 8002, all interfaces,
so the Ack button works from a phone on the same Wi-Fi):

    GET  /alerts                     active alerts as JSON
    POST /alerts/<id>/ack?by=<who>   acknowledge one alert (the ntfy "Ack" button)
    POST /alerts/ack?robot=<id>      acknowledge every alert of a robot
    GET  /metrics                    fleet_alert_unacked{...} for the Grafana "Active alerts"
                                     panel, fleet_alerts_sent_total{kind}

Parameters: layout, port, bind, ntfy_url ("" = off), ntfy_topic, ntfy_public_topic (""= off;
public ntfy.sh, see README), ack_base (the address in Ack buttons; default this computer's
LAN address), desktop, escalate_after_s, repeat_s, max_escalations, batch_s, runbook_base.
"""
import json
import queue
import re
import socket
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from fleet_core.alerts import RUNBOOK_BASE, AlertManager
from fleet_interfaces.msg import HealthEvent
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from fleet_monitor.alert_channels import DesktopChannel, NtfyChannel

PUBLIC_NTFY = "https://ntfy.sh"


def lan_address():
    """This computer's address on the local network (no packet is sent), or 127.0.0.1."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


def metrics_text(manager, sent):
    """Prometheus text format: one fleet_alert_unacked series per unacknowledged alert."""
    def esc(v):
        return str(v).replace("\\", "\\\\").replace('"', '\\"').replace("\n", " ")
    lines = ["# HELP fleet_alert_unacked Unacknowledged alert; value: when it was raised (s)",
             "# TYPE fleet_alert_unacked gauge"]
    for a in manager.unacked():
        labels = {"id": a.id, "robot": a.robot, "fault": a.fault, "severity": a.severity,
                  "zone": a.zone or "UNKNOWN", "layout": a.layout, "runbook": a.runbook,
                  "escalations": a.escalations}
        text = ",".join(f'{k}="{esc(v)}"' for k, v in labels.items())
        lines.append(f"fleet_alert_unacked{{{text}}} {a.raised_at:.3f}")
    lines += ["# HELP fleet_alerts_sent_total Notifications sent, by kind",
              "# TYPE fleet_alerts_sent_total counter"]
    for kind in ("alert", "escalation", "warnings", "resolved"):
        lines.append(f'fleet_alerts_sent_total{{kind="{kind}"}} {sent.get(kind, 0)}')
    return "\n".join(lines) + "\n"


class AlertsNode(Node):
    def __init__(self, channels=None):
        super().__init__("fleet_alerts")
        p = self.declare_parameter
        self.layout = p("layout", "").value
        self.port = p("port", 8002).value
        bind = p("bind", "0.0.0.0").value
        self.manager = AlertManager(
            escalate_after_s=float(p("escalate_after_s", 300.0).value),
            repeat_s=float(p("repeat_s", 300.0).value),
            max_escalations=int(p("max_escalations", 6).value),
            batch_s=float(p("batch_s", 60.0).value),
            runbook_base=p("runbook_base", RUNBOOK_BASE).value)
        ack_base = p("ack_base", "").value or f"http://{lan_address()}:{self.port}"
        log = self.get_logger().warning
        if channels is None:
            channels = []
            if p("ntfy_url", "http://localhost:8090").value:
                channels.append(NtfyChannel(self.get_parameter("ntfy_url").value,
                                            p("ntfy_topic", "fleet-alerts").value, ack_base,
                                            log=log))
            if p("ntfy_public_topic", "").value:
                channels.append(NtfyChannel(PUBLIC_NTFY,
                                            self.get_parameter("ntfy_public_topic").value,
                                            ack_base, name="ntfy.sh", log=log))
            if p("desktop", True).value:
                channels.append(DesktopChannel(log=log))
        self.channels = channels
        self.lock = threading.Lock()
        self.sent = {}
        self.outbox = queue.Queue()
        threading.Thread(target=self._sender, daemon=True).start()
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(HealthEvent, "/fleet/events", self.on_event, qos)
        self.create_timer(1.0, self.on_tick)
        self.server = None
        try:
            self.server = ThreadingHTTPServer((bind, self.port), make_handler(self))
        except OSError as e:
            self.get_logger().error(f"alerts API off, cannot open port {self.port}: {e}")
        else:
            self.server.daemon_threads = True
            threading.Thread(target=self.server.serve_forever, daemon=True).start()
        names = ", ".join(c.name for c in self.channels) or "none"
        self.get_logger().info(f"alerts to {names}; ack at {ack_base}/alerts/<id>/ack")

    # ---- events in, notifications out --------------------------------------------------
    def on_event(self, msg):
        with self.lock:
            out = self.manager.on_event(msg.robot_id, msg.fault, msg.detail, time.time(),
                                        zone=msg.zone, layout=self.layout)
        self.dispatch(out)

    def on_tick(self):
        with self.lock:
            out = self.manager.tick(time.time())
        self.dispatch(out)

    def dispatch(self, notifications):
        for n in notifications:
            self.get_logger().info(f"alert ({n.kind}, priority {n.priority}): {n.title}")
            with self.lock:
                self.sent[n.kind] = self.sent.get(n.kind, 0) + 1
            self.outbox.put(n)

    def _sender(self):
        """Channels can be slow (network): send from here, not from the ROS callbacks."""
        while True:
            n = self.outbox.get()
            for channel in self.channels:
                channel.send(n)

    # ---- the HTTP API ------------------------------------------------------------------
    def alerts_json(self):
        with self.lock:
            return {"active": [a.as_dict() for a in self.manager.active()],
                    "layout": self.layout}

    def ack(self, alert_id, by):
        with self.lock:
            ok, message = self.manager.ack(alert_id, time.time(), by)
        if ok:
            self.get_logger().info(f"{message} (by {by})")
        return ok, message

    def ack_robot(self, robot, by):
        with self.lock:
            ids = self.manager.ack_robot(robot, time.time(), by)
        if ids:
            self.get_logger().info(f"acknowledged {robot} alerts {ids} (by {by})")
        return True, f"acknowledged {len(ids)} alert(s) of {robot}"

    def metrics(self):
        with self.lock:
            return metrics_text(self.manager, dict(self.sent))


ACK_ONE = re.compile(r"^/alerts/(\d+)/ack$")


def make_handler(node):
    class Handler(BaseHTTPRequestHandler):
        def send(self, code, body, kind="application/json"):
            data = body.encode()
            try:
                self.send_response(code)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                # The ntfy web app presses Ack from its own page (another origin).
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_OPTIONS(self):                  # CORS preflight from the ntfy web app
            try:
                self.send_response(204)
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
                self.send_header("Access-Control-Allow-Headers", "*")
                self.end_headers()
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            path = urllib.parse.urlparse(self.path).path
            if path == "/alerts":
                self.send(200, json.dumps(node.alerts_json()))
            elif path == "/metrics":
                self.send(200, node.metrics(), "text/plain; version=0.0.4")
            else:
                self.send(404, json.dumps({"message": "not found"}))

        def do_POST(self):
            url = urllib.parse.urlparse(self.path)
            query = urllib.parse.parse_qs(url.query)
            by = (query.get("by") or ["operator"])[0][:40]
            m = ACK_ONE.match(url.path)
            if m:
                ok, message = node.ack(int(m.group(1)), by)
                self.send(200 if ok else 404, json.dumps({"ok": ok, "message": message}))
            elif url.path == "/alerts/ack" and query.get("robot"):
                ok, message = node.ack_robot(query["robot"][0], by)
                self.send(200, json.dumps({"ok": ok, "message": message}))
            else:
                self.send(404, json.dumps({"ok": False, "message": "not found"}))

        def log_message(self, *args):
            pass

    return Handler


def main():
    node = None
    try:
        rclpy.init()
        node = AlertsNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if node is not None and node.server is not None:
            node.server.shutdown()
            node.server.server_close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
