"""The fast offline runner, end to end (in a subprocess, so no real rclpy can interfere)."""
import json
import os
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def test_a_short_run_writes_what_a_ros_run_writes(tmp_path):
    sched = tmp_path / "schedule.json"
    sched.write_text(json.dumps({"robots": ["r1", "r2", "r3"], "duration_s": 60.0, "seed": 1,
                                 "injections": [{
                                     "iid": "i001", "sid": "S5", "label": "estop",
                                     "fault": "ESTOP", "robots": ["r2"], "t_on": 20.0,
                                     "t_off": 40.0, "zone_radius_m": 0.0, "pick": 0}]}))
    out = tmp_path / "run"
    subprocess.run([sys.executable, "-m", "fleet_fastsim.run", "--layout", "factory_loop",
                    "--robots", "3", "--traffic", "priority", "--schedule", str(sched),
                    "--out", str(out), "--seconds", "60", "--quiet"],
                   cwd=REPO, check=True, timeout=300)
    for name in ("telemetry.jsonl", "privileged.jsonl", "events.jsonl", "applied.jsonl",
                 "fastsim.json", "done"):
        assert (out / name).exists(), name
    tel = [json.loads(x) for x in (out / "telemetry.jsonl").read_text().splitlines()]
    assert {r["serialNumber"] for r in tel} == {"r1", "r2", "r3"}
    assert len(tel) >= 3 * 2 * 55                       # 2 Hz per robot
    assert any(r["driving"] for r in tel) and any(not r["driving"] for r in tel)
    assert any(r["nodeStates"] and r["lastNodeId"] and r["orderId"] for r in tel)
    estopped = [r["timestamp"] for r in tel
                if r["serialNumber"] == "r2" and r["safetyState"]["eStop"] != "NONE"]
    assert estopped and 20.0 <= min(estopped) <= 21.0 and max(estopped) <= 41.0
    (applied,) = [json.loads(x) for x in (out / "applied.jsonl").read_text().splitlines()]
    assert applied["robots"] == ["r2"]
    stats = json.loads((out / "fastsim.json").read_text())
    assert stats["sim_s"] == 60.0 and stats["speedup"] > 0
