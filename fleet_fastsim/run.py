"""Fast offline runner: one benchmark run with the real fleet code on a simulated clock.

    python -m fleet_fastsim.run --layout factory_loop --robots 10 --traffic zones \
        --schedule grid/runs/<id>/schedule.json --out grid/runs/<id>

It builds the same nodes as `ros2 launch fleet_bringup fleet.launch.py` with the benchmark
settings (monitor with jam_fault_s:=0 and no MQTT or metrics; robots doing jobs; the
dispatcher; no web panel, alerts or viewer) plus bench_recorder and bench_injector, and
runs them in one process on a simulated clock, as fast as the CPU allows. The fleet code is
the real code from ros2_ws/src and fleet_core; only rclpy and the message types are
replaced, by fleet_fastsim/fakeros. The output files are the same as a ROS run's
(telemetry.jsonl, privileged.jsonl, events.jsonl, applied.jsonl), plus fastsim.json with the
wall time it took.

What differs from a ROS run: messages arrive with no delay and are never dropped, and every
node runs in one thread in a fixed order, so a run is deterministic. Check a few runs
against real ROS runs before relying on it (see docs/benchmark.md).
"""
import argparse
import json
import os
import random
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(REPO, "ros2_ws", "src")
FAKEROS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fakeros")
COOLDOWN_S = 120.0


def _use_fake_ros():
    """Put the stand-ins first on sys.path; refuse if a real rclpy is already loaded."""
    if "rclpy" in sys.modules and not getattr(sys.modules["rclpy"], "BUS", None):
        raise RuntimeError("a real rclpy is already imported: run fleet_fastsim in its own process")
    os.environ.setdefault("FLEET_SIM_SHARE", os.path.join(SRC, "fleet_sim"))
    os.environ.setdefault("FLEET_IFACE", os.path.join(SRC, "fleet_interfaces"))
    for p in reversed([FAKEROS, os.path.join(SRC, "fleet_sim"), os.path.join(SRC, "fleet_monitor"),
                       os.path.join(REPO, "fleet_core"), os.path.join(REPO, "fleet_bench")]):
        if p not in sys.path:
            sys.path.insert(0, p)


def run(layout, robots, traffic, schedule, out, duration_s=None, cooldown_s=COOLDOWN_S,
        progress=None):
    """Run one benchmark run; returns {"sim_s", "wall_s", "speedup"}."""
    _use_fake_ros()
    import rclpy
    from fleet_monitor.monitor_node import MonitorNode
    from fleet_sim import factory_map as fm
    from fleet_sim.bench_injector import BenchInjector
    from fleet_sim.bench_recorder import BenchRecorder
    from fleet_sim.dispatcher_node import DispatcherNode
    from fleet_sim.robot_node import RobotNode
    from fleet_sim.scene import write_scene
    from rclpy.node import Node

    os.makedirs(out, exist_ok=True)
    with open(schedule, encoding="utf-8") as f:
        sched = json.load(f)
    if duration_s is None:
        duration_s = float(sched["duration_s"]) + (cooldown_s if sched["injections"] else 0.0)
    seed, offset = int(sched.get("seed", 0)) or 1, float(sched.get("start_offset", 0.0))
    random.seed(seed)                                  # the robots' sensor noise
    fm.use(layout)
    _, robot_xml = write_scene(layout, os.path.join(SRC, "fleet_sim", "models"),
                               os.path.join(out, "scene"))
    ids = [f"r{i}" for i in range(1, robots + 1)]

    def make(cls, params):
        Node.NEXT_PARAMS = params
        return cls()

    make(MonitorNode, {"expected_robots": ids, "layout": layout, "metrics_port": 0,
                       "mqtt_host": "", "jam_fault_s": 0.0})
    for i, rid in enumerate(ids):                      # as in fleet.launch.py
        make(RobotNode, {"robot_id": rid, "drain_rate": 0.7 + 0.15 * i, "peers": robots - 1,
                         "traffic": traffic, "model": robot_xml, "layout": layout,
                         "jobs": True, "start_fraction": i / robots + offset})
    make(DispatcherNode, {"layout": layout, "seed": seed})
    recorder = make(BenchRecorder, {"out_dir": out})
    if sched["injections"]:
        make(BenchInjector, {"schedule": schedule, "out_dir": out})
    t0 = time.perf_counter()
    t = 0.0
    while t < duration_s:
        t = min(duration_s, t + 10.0)
        rclpy.run_until(t)
        if progress:
            progress(t, duration_s)
    recorder.close()
    wall = time.perf_counter() - t0
    stats = {"layout": layout, "robots": robots, "traffic": traffic, "sim_s": duration_s,
             "wall_s": round(wall, 1), "speedup": round(duration_s / wall, 2) if wall else None}
    with open(os.path.join(out, "fastsim.json"), "w", encoding="utf-8") as f:
        json.dump(stats, f, indent=1)
    return stats


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--layout", required=True)
    ap.add_argument("--robots", type=int, required=True)
    ap.add_argument("--traffic", default="zones", choices=["zones", "priority"])
    ap.add_argument("--schedule", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seconds", type=float, help="simulated length (default: schedule + cooldown)")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args(argv)

    def show(t, total):
        if not a.quiet and int(t) % 300 == 0:
            print(f"{a.out}: {t:.0f}/{total:.0f} s", flush=True)

    stats = run(a.layout, a.robots, a.traffic, a.schedule, a.out, a.seconds, progress=show)
    print(json.dumps(stats))
    with open(os.path.join(a.out, "done"), "w", encoding="utf-8") as f:
        f.write("fastsim\n")


if __name__ == "__main__":
    main()
