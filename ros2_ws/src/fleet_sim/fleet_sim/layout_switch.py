"""fleet_layout: run the fleet on a warehouse layout, and switch layout when asked over MQTT.

    ros2 run fleet_sim fleet_layout robots:=10                       # factory_loop
    ros2 run fleet_sim fleet_layout robots:=10 layout:=cross_dock    # start on another layout
    ros2 run fleet_sim fleet_layout robots:=10 --mqtt-port 1884      # another broker

Any name:=value argument goes to `ros2 launch fleet_bringup fleet.launch.py`. The service
starts that launch, then listens on MQTT:

    fleet/layout/set     {"layout": "narrow_aisle"}    a request (the control panel sends it)
    fleet/layout/active  {"layout": ..., "title": ..., "state": "running" | "switching" |
                          "stopped", "available": [...], "stamp": ...}   retained, so a page
                          opened later sees it too

On a request it stops every robot, the dispatcher, the monitor and the control panel
(Ctrl-C to the whole launch), and starts them again on the new layout. Ctrl-C here stops
the fleet and the service.
"""
import json
import os
import queue
import signal
import subprocess
import sys
import time

from fleet_sim import factory_map as fm

SET_TOPIC = "fleet/layout/set"
ACTIVE_TOPIC = "fleet/layout/active"
STOP_WAIT_S = 15.0          # how long the fleet gets to shut down cleanly before SIGTERM


def launch_command(args, layout):
    return ["ros2", "launch", "fleet_bringup", "fleet.launch.py", *args, f"layout:={layout}"]


def parse_request(payload, current):
    """The layout a fleet/layout/set message asks for, or (None, why not)."""
    try:
        name = str(json.loads(payload)["layout"])
    except (ValueError, KeyError, TypeError):
        return None, "bad request (want {\"layout\": name})"
    if name not in fm.available():
        return None, f"unknown layout {name!r}"
    if name == current:
        return None, f"already on {name}"
    return name, ""


class LayoutSupervisor:
    """Runs one fleet launch at a time and restarts it on another layout.

    start_process(cmd) returns a Popen-like object (pid, poll, wait); publish(state dict) is
    told about every change. Both are injectable so the logic can be tested without ROS.
    """

    def __init__(self, launch_args, layout, start_process=None, publish=None, log=None):
        fm.load(layout)                                  # fail early on a bad name
        self.args, self.layout = list(launch_args), layout
        self.start_process = start_process or (
            lambda cmd: subprocess.Popen(cmd, start_new_session=True))
        self.publish = publish or (lambda state: None)
        self.log = log or (lambda text: print(text, flush=True))
        self.proc = None
        self.state = "stopped"
        self.requests = queue.Queue()

    def status(self):
        return {"layout": self.layout, "title": fm.load(self.layout)["title"],
                "state": self.state, "available": fm.available(),
                "titles": {n: fm.load(n)["title"] for n in fm.available()},
                "stamp": round(time.time(), 3)}

    def _set_state(self, state):
        self.state = state
        self.publish(self.status())

    def start(self):
        self.log(f"fleet_layout: starting the fleet on {self.layout}")
        self.proc = self.start_process(launch_command(self.args, self.layout))
        self._set_state("running")

    def stop(self):
        """Ctrl-C the whole launch (every node), then make sure it is gone."""
        if self.proc is None or self.proc.poll() is not None:
            self.proc = None
            return
        for sig, wait_s in ((signal.SIGINT, STOP_WAIT_S), (signal.SIGTERM, 5.0),
                            (signal.SIGKILL, 5.0)):
            try:
                os.killpg(os.getpgid(self.proc.pid), sig)
            except (ProcessLookupError, PermissionError):
                break
            try:
                self.proc.wait(timeout=wait_s)
                break
            except subprocess.TimeoutExpired:
                self.log(f"fleet_layout: fleet still running, sending {sig.name}")
        self.proc = None

    def switch(self, name):
        """Stop the fleet and start it again on layout `name`. Returns seconds taken."""
        started = time.monotonic()
        self.log(f"fleet_layout: switching {self.layout} -> {name}")
        old = self.layout
        self.layout = name
        self.state = "switching"
        self.publish(dict(self.status(), previous=old))
        self.stop()
        self.start()
        return time.monotonic() - started

    def request(self, payload):
        """An MQTT request arrived (any thread): queue it for the main loop."""
        self.requests.put(payload)

    def handle_requests(self, timeout_s=1.0):
        """Handle queued requests. Returns False once the fleet has exited on its own."""
        try:
            payload = self.requests.get(timeout=timeout_s)
        except queue.Empty:
            payload = None
        if payload is not None:
            name, why = parse_request(payload, self.layout)
            if name is None:
                self.log(f"fleet_layout: ignored request: {why}")
            else:
                took = self.switch(name)
                self.log(f"fleet_layout: fleet restarted on {name} ({took:.1f} s to restart)")
        if self.proc is not None and self.proc.poll() is not None:
            self.log("fleet_layout: the fleet stopped on its own")
            self._set_state("stopped")
            return False
        return True


def start_mqtt(supervisor, host, port):
    """Connect to the broker in the background; returns the client, or None if unavailable."""
    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        print("fleet_layout: paho-mqtt missing, layout switching off", file=sys.stderr)
        return None
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"fleet_layout_{os.getpid()}")
    client.will_set(ACTIVE_TOPIC, json.dumps({"state": "stopped"}), qos=1, retain=True)

    def on_connect(c, userdata, flags, reason, properties):
        c.subscribe(SET_TOPIC, qos=1)
        c.publish(ACTIVE_TOPIC, json.dumps(supervisor.status()), qos=1, retain=True)

    client.on_connect = on_connect
    client.on_message = lambda c, userdata, msg: supervisor.request(msg.payload)
    client.connect_async(host, port)
    client.loop_start()
    supervisor.publish = lambda state: client.publish(ACTIVE_TOPIC, json.dumps(state), qos=1,
                                                      retain=True)
    return client


def split_args(argv):
    """(launch args, layout, mqtt host, mqtt port) from the command line."""
    launch, layout, host, port = [], fm.DEFAULT, "localhost", 1883
    it = iter(argv)
    for arg in it:
        if arg == "--mqtt-host":
            host = next(it)
        elif arg == "--mqtt-port":
            port = int(next(it))
        elif arg.startswith("layout:="):
            layout = arg.split(":=", 1)[1]
        elif arg.startswith("--ros-args"):
            break
        else:
            launch.append(arg)
    # The fleet's own MQTT telemetry goes to the same broker.
    if not any(a.startswith("mqtt_host:=") for a in launch):
        launch.append(f"mqtt_host:={host}")
    if not any(a.startswith("mqtt_port:=") for a in launch):
        launch.append(f"mqtt_port:={port}")
    return launch, layout, host, port


def main(argv=None):
    launch, layout, host, port = split_args(sys.argv[1:] if argv is None else argv)
    supervisor = LayoutSupervisor(launch, layout)
    client = start_mqtt(supervisor, host, port)
    stopping = []
    signal.signal(signal.SIGTERM, lambda *_: stopping.append(True))
    signal.signal(signal.SIGINT, signal.default_int_handler)   # Ctrl-C even if started in
                                                               # the background of a script
    try:
        supervisor.start()
        print(f"fleet_layout: switch with MQTT {SET_TOPIC} on {host}:{port}, "
              f"layouts: {', '.join(fm.available())}", flush=True)
        while not stopping and supervisor.handle_requests():
            pass
    except KeyboardInterrupt:
        pass
    finally:
        supervisor.stop()
        supervisor.state = "stopped"
        if client is not None:
            client.publish(ACTIVE_TOPIC, json.dumps(supervisor.status()), qos=1,
                           retain=True).wait_for_publish(2.0)
            client.loop_stop()
            client.disconnect()


if __name__ == "__main__":
    main()
