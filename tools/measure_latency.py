"""Measure how long the monitor takes to detect each fault.

With the fleet running, this injects every fault several times, timing each one from the
moment of injection to the HealthEvent that reports it, then recovers the robot and waits
until it is HEALTHY again before the next trial.

    source /opt/ros/jazzy/setup.bash && source .venv/bin/activate
    source ros2_ws/install/setup.bash
    python tools/measure_latency.py                    # 10 trials per fault on r1..r3
    python tools/measure_latency.py --trials 3 --robots r1 r2

Writes results/latency.csv (one row per trial) and prints median and max per fault.
"""
import argparse
import csv
import os
import statistics
import sys
import time

import rclpy
from fleet_interfaces.msg import FleetSummary, HealthEvent
from fleet_interfaces.srv import ClearFault, InjectFault
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

FAULTS = ["HEARTBEAT_TIMEOUT", "SENSOR_FREEZE", "MOTOR_STALL", "LOW_BATTERY", "ESTOP"]
LATCHED = {"MOTOR_STALL", "ESTOP"}
# Detector windows. Measured latency lands within about half a second either side: the
# window counts from the last good heartbeat (up to 0.5 s before the injection), and
# detection waits for the next heartbeat (every 0.5 s) and the next evaluate tick (0.1 s).
WINDOW_S = {"HEARTBEAT_TIMEOUT": 3.0, "SENSOR_FREEZE": 5.0, "MOTOR_STALL": 2.0,
            "LOW_BATTERY": 0.0, "ESTOP": 0.0}


class Probe:
    def __init__(self):
        self.node = rclpy.create_node("latency_probe")
        self.states = {}
        self.events = []                      # (receive time, robot, fault, detail)
        self.node.create_subscription(FleetSummary, "/fleet/summary", self.on_summary, 10)
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(HealthEvent, "/fleet/events", self.on_event, qos)
        self.clear = self.node.create_client(ClearFault, "/fleet/clear_fault")

    def on_summary(self, msg):
        self.states = {r.robot_id: r.state for r in msg.robots}

    def on_event(self, msg):
        self.events.append((time.monotonic(), msg.robot_id, msg.fault, msg.detail))

    def spin_until(self, condition, timeout_s):
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"{client.srv_name} not available: is the fleet running?")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        return future.result()

    def inject(self, robot, fault, enable):
        client = self.node.create_client(InjectFault, f"/{robot}/inject_fault")
        try:
            return self.call(client, InjectFault.Request(fault=fault, enable=enable))
        finally:
            self.node.destroy_client(client)

    def trial(self, robot, fault, timeout_s=30.0):
        """One injection. Returns the detection latency in seconds, or None on timeout."""
        if not self.spin_until(lambda: self.states.get(robot) == "HEALTHY", 120.0):
            raise RuntimeError(f"{robot} did not become HEALTHY (now {self.states.get(robot)})")
        start = time.monotonic()
        self.inject(robot, fault, True)
        found = []

        def detected():
            found[:] = [t for t, r, f, d in self.events
                        if t >= start and r == robot and f == fault and d == "raised"]
            return bool(found)

        ok = self.spin_until(detected, timeout_s)
        self.inject(robot, fault, False)
        if fault in LATCHED:                  # operator clear, once the fault is gone
            self.spin_until(lambda: False, 1.2)     # let a fresh heartbeat arrive
            for _ in range(10):
                reply = self.call(self.clear, ClearFault.Request(robot_id=robot, fault=fault))
                if reply.success or "not latched" in reply.message:
                    break
                self.spin_until(lambda: False, 0.5)
        return found[0] - start if ok else None


def summarize(rows):
    """{fault: (count, median, max, misses)} from [(fault, robot, trial, latency or None)]."""
    out = {}
    for fault in FAULTS:
        values = [r[3] for r in rows if r[0] == fault and r[3] is not None]
        misses = sum(1 for r in rows if r[0] == fault and r[3] is None)
        if values or misses:
            out[fault] = (len(values), statistics.median(values) if values else float("nan"),
                          max(values) if values else float("nan"), misses)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--trials", type=int, default=10)
    parser.add_argument("--robots", nargs="+", default=["r1", "r2", "r3"])
    parser.add_argument("--faults", nargs="+", default=FAULTS, choices=FAULTS)
    parser.add_argument("--out", default="results/latency.csv")
    args = parser.parse_args()

    rclpy.init()
    probe = Probe()
    rows = []
    try:
        probe.spin_until(lambda: bool(probe.states), 10.0)
        for fault in args.faults:
            for k in range(args.trials):
                robot = args.robots[k % len(args.robots)]
                latency = probe.trial(robot, fault)
                rows.append((fault, robot, k + 1, latency))
                shown = f"{latency:.2f} s" if latency is not None else "NOT DETECTED"
                print(f"{fault:18s} trial {k + 1:2d} on {robot}: {shown}", flush=True)
    except KeyboardInterrupt:
        print("stopped early; saving what we have")
    finally:
        probe.node.destroy_node()
        rclpy.try_shutdown()

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    with open(args.out, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["fault", "robot", "trial", "latency_s"])
        for fault, robot, trial, latency in rows:
            writer.writerow([fault, robot, trial, "" if latency is None else f"{latency:.3f}"])
    print(f"\n{len(rows)} rows written to {args.out}\n")
    print(f"{'fault':18s} {'n':>3s} {'median s':>9s} {'max s':>7s} {'window s':>9s} misses")
    for fault, (n, med, worst, misses) in summarize(rows).items():
        print(f"{fault:18s} {n:3d} {med:9.2f} {worst:7.2f} {WINDOW_S[fault]:9.1f} {misses:6d}")
    return 0 if rows and all(r[3] is not None for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
