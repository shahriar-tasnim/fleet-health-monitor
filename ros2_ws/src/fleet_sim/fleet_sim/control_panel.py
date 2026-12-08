"""Fleet control page: a small web page with one row per robot and operator buttons.

    ros2 run fleet_sim control_panel                 # http://localhost:8001
    (started by fleet.launch.py; the Grafana dashboard shows it in a panel)

Each row shows the robot's health, job and battery, with buttons for:
    E-STOP   press the robot's E-stop
    RESET    turn off every test fault and E-stop, then clear latched faults
    test faults (stall, sensor freeze, low battery, radio loss), on and off

At the top, "Warehouse layout" picks another floor plan and "Load layout" (after a confirm)
asks the fleet_layout service over MQTT (fleet/layout/set) to restart the fleet on it.
Below it, "Active alerts" lists the alerts from fleet_alerts (alerts_url) with an "Ack"
button that stops their escalation.

It only listens on 127.0.0.1, so only someone on this computer can press anything.
"""
import json
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from fleet_interfaces.msg import FleetSummary, TaskStatus
from fleet_interfaces.srv import ClearFault, InjectFault
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from fleet_sim import factory_map as fm
from fleet_sim.faults import KNOWN
from fleet_sim.layout_switch import ACTIVE_TOPIC, SET_TOPIC

TEST_FAULTS = ["MOTOR_STALL", "SENSOR_FREEZE", "LOW_BATTERY", "HEARTBEAT_TIMEOUT", "OBSTACLE"]
LATCHING = ("MOTOR_STALL", "ESTOP", "JAM")


def robot_rows(health, jobs, injected):
    """Rows for the page. health: {id: RobotState}, jobs: {id: TaskStatus}, injected: {id: set}."""
    rows = []
    for rid in sorted(set(health) | set(jobs), key=lambda r: (len(r), r)):
        h, j = health.get(rid), jobs.get(rid)
        rows.append({
            "robot": rid,
            "state": h.state if h else "UNKNOWN",
            "active": list(h.active_faults) if h else [],
            "latched": list(h.latched_faults) if h else [],
            "job": describe_job(j),
            "battery": round(j.battery_pct) if j else None,
            "injected": sorted(injected.get(rid, ())),
        })
    return rows


def describe_job(status):
    if status is None:
        return ""
    words = {"idle": "idle", "to_pickup": "to", "loading": "loading at", "to_dropoff": "carrying",
             "unloading": "unloading at", "to_charger": "to charger", "charging": "charging at",
             "leaving_dock": "leaving dock"}
    what = words.get(status.state, status.state)
    if status.state == "idle":
        return "idle"
    cargo = f"{status.cargo} -> " if status.state == "to_dropoff" else ""
    return f"{what} {cargo}{status.destination}".strip()


class ControlPanel(Node):
    def __init__(self):
        super().__init__("fleet_control")
        self.port = self.declare_parameter("port", 8001).value
        self.layout = self.declare_parameter("layout", "").value
        self.alerts_url = self.declare_parameter("alerts_url", "http://localhost:8002").value
        self.layout_service = None             # latest fleet/layout/active message, if any
        self.mqtt = self.start_mqtt(self.declare_parameter("mqtt_host", "localhost").value,
                                    self.declare_parameter("mqtt_port", 1883).value)
        self.health, self.jobs, self.injected = {}, {}, {}
        self.lock = threading.Lock()
        self.create_subscription(FleetSummary, "/fleet/summary", self.on_summary, 10)
        self.create_subscription(TaskStatus, "/fleet/task_status", self.on_job, 50)
        self.clear_client = self.create_client(ClearFault, "/fleet/clear_fault")
        self.inject_clients = {}

    # ---- alerts (from fleet_alerts) -----------------------------------------------------
    def alerts(self):
        """Active alerts from fleet_alerts, or None if it is not running."""
        if not self.alerts_url:
            return None
        try:
            with urllib.request.urlopen(f"{self.alerts_url}/alerts", timeout=0.5) as r:
                return json.load(r)["active"]
        except (OSError, ValueError, KeyError):
            return None

    def ack_alert(self, alert_id):
        """Acknowledge an alert (stops its escalation). Returns a message for the page."""
        if not self.alerts_url:
            return "alerts are off"
        req = urllib.request.Request(f"{self.alerts_url}/alerts/{int(alert_id)}/ack?by=grafana",
                                     data=b"", method="POST")
        try:
            with urllib.request.urlopen(req, timeout=2) as r:
                return json.load(r)["message"]
        except urllib.error.HTTPError as e:
            return json.load(e).get("message", f"HTTP {e.code}")
        except (OSError, ValueError, KeyError):
            return "the fleet_alerts service is not reachable"

    # ---- warehouse layout ---------------------------------------------------------------
    def start_mqtt(self, host, port):
        if not host:
            return None
        try:
            import paho.mqtt.client as mqtt
        except ImportError:
            return None
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                             client_id=f"fleet_control_{self.port}_{id(self)}")
        client.on_connect = lambda c, *a: c.subscribe(ACTIVE_TOPIC, qos=1)
        client.on_message = self.on_layout_message
        client.connect_async(host, port)
        client.loop_start()
        return client

    def on_layout_message(self, client, userdata, msg):
        try:
            state = json.loads(msg.payload)
        except ValueError:
            return
        with self.lock:
            self.layout_service = state if state.get("state") != "stopped" else None

    def layout_info(self):
        names = fm.available()
        with self.lock:
            service = self.layout_service
        return {"active": self.layout, "names": names,
                "titles": {n: fm.load(n)["title"] for n in names},
                "service": service is not None,
                "service_state": service.get("state") if service else "",
                "service_layout": service.get("layout") if service else ""}

    def request_layout(self, name):
        """Ask fleet_layout to restart the fleet on `name`. Returns a message for the page."""
        if name not in fm.available():
            return f"unknown layout {name}"
        if name == self.layout:
            return f"already on {name}"
        if self.mqtt is None or not self.mqtt.is_connected():
            return "no MQTT broker: cannot ask for a layout switch"
        if self.layout_info()["service"] is False:
            return ("the fleet_layout service is not running: start the fleet with "
                    "'ros2 run fleet_sim fleet_layout robots:=10' to switch layouts")
        self.mqtt.publish(SET_TOPIC, json.dumps({"layout": name}), qos=1)
        return f"switching to {name}: the fleet restarts in a few seconds"

    def on_summary(self, msg):
        with self.lock:
            self.health = {r.robot_id: r for r in msg.robots}

    def on_job(self, msg):
        with self.lock:
            self.jobs[msg.robot_id] = msg

    def rows(self):
        with self.lock:
            return robot_rows(self.health, self.jobs, self.injected)

    # ---- service calls (from the web server's threads) --------------------------------------
    def call(self, client, request, timeout_s=3.0):
        if not client.wait_for_service(timeout_sec=timeout_s):
            return None
        future = client.call_async(request)
        end = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)                   # the executor thread completes the future
        return future.result() if future.done() else None

    def inject(self, rid, fault, enable):
        with self.lock:
            client = self.inject_clients.get(rid)
            if client is None:
                client = self.inject_clients[rid] = self.create_client(
                    InjectFault, f"/{rid}/inject_fault")
        reply = self.call(client, InjectFault.Request(fault=fault, enable=enable))
        if reply is not None and reply.success:
            with self.lock:
                faults = self.injected.setdefault(rid, set())
                (faults.add if enable else faults.discard)(fault)
        return reply

    def clear(self, rid, fault):
        return self.call(self.clear_client, ClearFault.Request(robot_id=rid, fault=fault))

    def act(self, rid, action, fault=""):
        """One button press. Returns a short message for the page."""
        if action == "estop":
            reply = self.inject(rid, "ESTOP", True)
            return f"{rid}: E-stop pressed" if reply else f"{rid} is not answering"
        if action == "fault":
            if fault not in TEST_FAULTS:
                return f"unknown fault {fault}"
            enable = fault not in self.injected.get(rid, set())
            reply = self.inject(rid, fault, enable)
            return f"{rid}: {reply.message}" if reply else f"{rid} is not answering"
        if action == "reset":
            for f in KNOWN:                       # turn every fault off, even ones set elsewhere
                self.inject(rid, f, False)
            time.sleep(1.2)                       # a fresh heartbeat must reach the monitor
            cleared = []
            for f in LATCHING:
                for _ in range(6):
                    reply = self.clear(rid, f)
                    if reply is None or reply.success or "not latched" in reply.message:
                        break
                    time.sleep(0.5)               # e.g. E-stop still reported as pressed
                if reply is not None and reply.success:
                    cleared.append(f)
            extra = f", cleared {', '.join(cleared)}" if cleared else ""
            return f"{rid}: all faults off{extra}"
        return f"unknown action {action}"


def make_handler(panel):
    class Handler(BaseHTTPRequestHandler):
        def send(self, code, body, kind="application/json"):
            data = body.encode()
            try:
                self.send_response(code)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass                          # the page was closed mid-request

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send(200, PAGE, "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self.send(200, json.dumps({"robots": panel.rows(), "faults": TEST_FAULTS,
                                           "layout": panel.layout_info(),
                                           "alerts": panel.alerts()}))
            else:
                self.send(404, json.dumps({"error": "not found"}))

        def do_POST(self):
            if self.path not in ("/api/action", "/api/layout", "/api/ack"):
                return self.send(404, json.dumps({"error": "not found"}))
            try:
                length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(length) or b"{}")
                if self.path == "/api/layout":
                    message = panel.request_layout(str(body["layout"]))
                elif self.path == "/api/ack":
                    message = panel.ack_alert(int(body["id"]))
                else:
                    message = panel.act(str(body["robot"]), str(body["action"]),
                                        str(body.get("fault", "")))
            except (KeyError, ValueError) as e:
                return self.send(400, json.dumps({"error": f"bad request: {e}"}))
            panel.get_logger().info(f"operator: {message}")
            self.send(200, json.dumps({"message": message}))

        def log_message(self, *args):          # keep the terminal quiet
            pass

    return Handler


PAGE = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>Fleet control</title>
<style>
  body { margin: 0; background: #181b1f; color: #ccccdc; font: 13px/1.4 Inter, Helvetica, Arial, sans-serif; }
  table { width: 100%; border-collapse: collapse; }
  th { text-align: left; color: #8e8e9e; font-weight: 500; padding: 4px 8px; border-bottom: 1px solid #2c3235; }
  td { padding: 3px 8px; border-bottom: 1px solid #22252b; white-space: nowrap; }
  .state { display: inline-block; min-width: 76px; text-align: center; border-radius: 3px; padding: 1px 6px;
           font-weight: 600; color: #fff; }
  .HEALTHY { background: #56a64b; } .DEGRADED { background: #e0752d; } .FAULTED { background: #e02f44; }
  .OFFLINE { background: #6e6e6e; } .UNKNOWN { background: #3274d9; }
  button { font: inherit; border: 1px solid #3d4147; background: #22252b; color: #ccccdc; border-radius: 3px;
           padding: 2px 8px; margin-right: 3px; cursor: pointer; }
  button:hover { border-color: #6e7277; }
  button.on { background: #b17a00; color: #fff; border-color: #b17a00; }
  button.estop { background: #c4162a; color: #fff; border-color: #c4162a; font-weight: 700; }
  button.estop.on { background: #6e0d18; }
  button.reset { border-color: #56a64b; color: #8ed27f; }
  .faults { color: #e0752d; } .muted { color: #6e7277; }
  #msg { padding: 6px 8px; color: #8e8e9e; min-height: 18px; }
  #layout { padding: 6px 8px; border-bottom: 1px solid #2c3235; display: flex; gap: 8px; align-items: center; }
  select { font: inherit; background: #22252b; color: #ccccdc; border: 1px solid #3d4147; border-radius: 3px; padding: 2px 4px; }
  button.load { border-color: #3274d9; color: #8ab8ff; }
  button.yes { background: #3274d9; color: #fff; border-color: #3274d9; }
  #layout-state { color: #8e8e9e; }
  #alerts { padding: 4px 8px 6px; border-bottom: 1px solid #2c3235; }
  #alerts .title { color: #8e8e9e; font-weight: 500; margin-bottom: 2px; }
  #alerts div.row { padding: 2px 0; }
  .sev { display: inline-block; min-width: 58px; text-align: center; border-radius: 3px; padding: 0 5px;
         font-weight: 600; color: #fff; margin-right: 6px; }
  .critical { background: #e02f44; } .warning { background: #e0752d; }
  .esc { color: #ff7383; font-weight: 600; }
  a { color: #8ab8ff; }
  button.ack { border-color: #e02f44; color: #ff9aa6; margin-left: 6px; }
</style></head><body>
<div id="layout"><span>Warehouse layout</span><select id="layout-pick"></select>
<button class="load" id="layout-load">Load layout</button><span id="layout-confirm"></span>
<span id="layout-state"></span></div>
<div id="alerts" style="display:none"></div>
<table><thead><tr><th>Robot</th><th>Health</th><th>Faults</th><th>Job</th><th>Battery</th>
<th>Operator</th><th>Test faults</th></tr></thead><tbody id="rows"></tbody></table>
<div id="msg">Buttons act on the live fleet.</div>
<script>
const LABEL = {MOTOR_STALL: "Stall", SENSOR_FREEZE: "Freeze", LOW_BATTERY: "Low batt",
               HEARTBEAT_TIMEOUT: "Radio loss", OBSTACLE: "Obstacle"};
let busy = false;
async function act(robot, action, fault) {
  busy = true;
  document.getElementById("msg").textContent = "working...";
  try {
    const r = await fetch("/api/action", {method: "POST", headers: {"Content-Type": "application/json"},
                                          body: JSON.stringify({robot, action, fault})});
    document.getElementById("msg").textContent = (await r.json()).message || "done";
  } catch (e) { document.getElementById("msg").textContent = "control panel not reachable"; }
  busy = false; refresh();
}
function cell(text, cls) { const td = document.createElement("td"); td.textContent = text;
  if (cls) td.className = cls; return td; }
function button(text, cls, onclick) { const b = document.createElement("button"); b.textContent = text;
  b.className = cls; b.onclick = onclick; return b; }
async function refresh() {
  if (busy) return;
  let data;
  try { data = await (await fetch("/api/state")).json(); }
  catch (e) { document.getElementById("layout-state").textContent = "fleet restarting or stopped..."; return; }
  if (data.layout) showLayout(data.layout);
  showAlerts(data.alerts);
  const body = document.getElementById("rows"); body.replaceChildren();
  for (const r of data.robots) {
    const tr = document.createElement("tr");
    tr.appendChild(cell(r.robot));
    const st = document.createElement("td"); const span = document.createElement("span");
    span.className = "state " + r.state; span.textContent = r.state; st.appendChild(span); tr.appendChild(st);
    const faults = [...new Set([...r.latched, ...r.active])];
    tr.appendChild(cell(faults.length ? faults.join(", ") : "-", faults.length ? "faults" : "muted"));
    tr.appendChild(cell(r.job || "-", r.job ? "" : "muted"));
    tr.appendChild(cell(r.battery === null ? "-" : r.battery + " %"));
    const ops = document.createElement("td");
    const pressed = r.injected.includes("ESTOP") || r.latched.includes("ESTOP");
    ops.appendChild(button("E-STOP", "estop" + (pressed ? " on" : ""), () => act(r.robot, "estop")));
    ops.appendChild(button("RESET", "reset", () => act(r.robot, "reset")));
    tr.appendChild(ops);
    const tests = document.createElement("td");
    for (const f of data.faults)
      tests.appendChild(button(LABEL[f] || f, r.injected.includes(f) ? "on" : "", () => act(r.robot, "fault", f)));
    tr.appendChild(tests);
    body.appendChild(tr);
  }
}
async function ack(id) {
  busy = true;
  document.getElementById("msg").textContent = "working...";
  try {
    const r = await fetch("/api/ack", {method: "POST", headers: {"Content-Type": "application/json"},
                                       body: JSON.stringify({id})});
    document.getElementById("msg").textContent = (await r.json()).message || "done";
  } catch (e) { document.getElementById("msg").textContent = "control panel not reachable"; }
  busy = false; refresh();
}
function showAlerts(alerts) {
  const box = document.getElementById("alerts");
  if (!alerts || !alerts.length) { box.style.display = "none"; return; }
  box.style.display = ""; box.replaceChildren();
  const t = document.createElement("div"); t.className = "title"; t.textContent = "Active alerts";
  box.appendChild(t);
  for (const a of alerts) {
    const row = document.createElement("div"); row.className = "row";
    const sev = document.createElement("span"); sev.className = "sev " + a.severity;
    sev.textContent = a.severity; row.appendChild(sev);
    const since = new Date(a.raised_at * 1000).toLocaleTimeString();
    row.appendChild(document.createTextNode(a.robot + ": " + a.description + " (" + a.fault + ")" +
      (a.zone && a.zone !== "UNKNOWN" ? " at " + a.zone : "") + ", since " + since + " "));
    if (a.escalations) { const e = document.createElement("span"); e.className = "esc";
      e.textContent = "escalated x" + a.escalations + " "; row.appendChild(e); }
    const link = document.createElement("a"); link.href = a.runbook; link.target = "_blank";
    link.textContent = "runbook"; row.appendChild(link);
    if (a.acked) row.appendChild(document.createTextNode("  acknowledged by " + a.acked_by));
    else row.appendChild(button("Ack", "ack", () => ack(a.id)));
    box.appendChild(row);
  }
}
let layoutNames = "";
function showLayout(info) {
  const pick = document.getElementById("layout-pick");
  const names = info.names.join(",");
  if (names !== layoutNames) {            // fill the list once (keep the user's choice)
    layoutNames = names; pick.replaceChildren();
    for (const n of info.names) { const o = document.createElement("option");
      o.value = n; o.textContent = info.titles[n] || n; pick.appendChild(o); }
    pick.value = info.active;
  }
  const title = info.titles[info.active] || info.active || "-";
  let text = "running: " + title;
  if (info.service_state === "switching") text = "switching to " + (info.titles[info.service_layout] || info.service_layout) + "...";
  else if (!info.service) text += " (switching needs the fleet_layout service)";
  document.getElementById("layout-state").textContent = text;
}
function confirmLayout() {
  const pick = document.getElementById("layout-pick"), box = document.getElementById("layout-confirm");
  const label = pick.options[pick.selectedIndex].textContent;
  box.replaceChildren();
  box.appendChild(document.createTextNode("Restart the whole fleet on " + label + "? "));
  box.appendChild(button("Yes, switch", "yes", async () => {
    box.replaceChildren(); busy = true;
    document.getElementById("msg").textContent = "working...";
    try {
      const r = await fetch("/api/layout", {method: "POST", headers: {"Content-Type": "application/json"},
                                            body: JSON.stringify({layout: pick.value})});
      document.getElementById("msg").textContent = (await r.json()).message || "done";
    } catch (e) { document.getElementById("msg").textContent = "control panel not reachable"; }
    busy = false;
  }));
  box.appendChild(button("Cancel", "", () => box.replaceChildren()));
}
document.getElementById("layout-load").onclick = confirmLayout;
refresh(); setInterval(refresh, 1000);
</script></body></html>
"""


def main():
    server = None
    try:
        rclpy.init()
        node = ControlPanel()
        try:
            server = ThreadingHTTPServer(("127.0.0.1", node.port), make_handler(node))
        except OSError as e:                      # port taken: the fleet runs fine without us
            node.get_logger().error(f"fleet control off, cannot open port {node.port}: {e}")
        else:
            server.daemon_threads = True
            threading.Thread(target=server.serve_forever, daemon=True).start()
            node.get_logger().info(f"fleet control on http://localhost:{node.port}")
        executor = MultiThreadedExecutor()        # service replies arrive while a request waits
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
        # Ctrl-C landed inside rclpy's wait or take: shutting down, not a crash.
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
