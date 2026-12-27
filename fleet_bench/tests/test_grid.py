"""The experiment grid: plan, score and summary (run needs ROS, so it is not tested here)."""
import json
import math
import os

from fleet_bench.vda import privileged_record, state_record

from fleet_bench import grid


def test_plan_writes_schedules_scripts_and_train_runs(tmp_path):
    runs = grid.plan(str(tmp_path), ["factory_loop"], [10], ["zones", "priority"], [1, 2], 1.0)
    ids = {r["id"] for r in runs}
    assert "factory_loop_r10_zones_s1" in ids and "factory_loop_r10_priority_train" in ids
    assert len(runs) == 6
    sched = json.loads((tmp_path / "runs/factory_loop_r10_zones_s1/schedule.json").read_text())
    assert sched["injections"] and sched["duration_s"] == 3600.0
    train = json.loads((tmp_path / "runs/factory_loop_r10_zones_train/schedule.json").read_text())
    assert train["injections"] == []
    sh = (tmp_path / "runs/factory_loop_r10_priority_s2/run.sh").read_text()
    assert "traffic:=priority" in sh and "jam_fault_s:=0" in sh and "bench_injector" in sh
    assert "bench_injector" not in (tmp_path / "runs/factory_loop_r10_zones_train/run.sh") \
        .read_text()
    assert os.access(tmp_path / "runs/factory_loop_r10_zones_s1/run.sh", os.X_OK)
    assert grid._seeds(["1-3", "7"]) == [1, 2, 3, 7]


def _write(path, rows):
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


def test_score_and_summary_end_to_end(tmp_path):
    """One tiny run: r1 stalls at t=60 (S4), r2 drives round a circle."""
    rid = "toy_r2_zones_s1"
    d = tmp_path / "runs" / rid
    d.mkdir(parents=True)
    tel, priv = [], []
    for k in range(400):
        t = k / 2
        stalled = 60 <= t < 120
        tel.append(state_record("r1", t, k, 0.0 if stalled else 0.34 * t % 5, 0.0, 0.0,
                                0.0 if stalled else 0.34, 0.0, 0.0, 80.0, True, False))
        w = 0.34 / 3.0
        tel.append(state_record("r2", t, k, 20 + 3 * math.cos(w * t), 3 * math.sin(w * t),
                                w * t + math.pi / 2, 0.0, 0.0, 0.0, 80.0, True, False))
        priv += [privileged_record("r1", t, "", -1.0, False, 0.0, 0.0),
                 privileged_record("r2", t, "", -1.0, False, 20.0, 0.0)]
    _write(d / "telemetry.jsonl", tel)
    _write(d / "privileged.jsonl", priv)
    _write(d / "applied.jsonl", [{"iid": "i001", "sid": "S4", "label": "single_robot_stop",
                                  "fault": "MOTOR_STALL", "robots": ["r1"], "t_on": 60.0,
                                  "t_off": 120.0, "zone_radius_m": 0.0, "pick": 0}])
    (d / "done").touch()
    (tmp_path / "plan.json").write_text(json.dumps({"runs": [
        {"id": rid, "layout": "toy", "robots": 2, "policy": "zones", "seed": 1,
         "train": False, "duration_s": 200.0}]}))
    rows = grid.score_grid(str(tmp_path), jobs=1, monitors=["ours", "B1@10", "B1@30", "B3"])
    by = {r["monitor"]: r for r in rows}
    assert by["ours"]["recall"] == 1.0 and by["ours"]["root_cause_accuracy"] == 1.0
    assert (d / "incidents.json").exists() and (d / "alerts_B3.jsonl").exists()
    grid.write_summary(str(tmp_path))
    md = (tmp_path / "summary.md").read_text()
    assert "| toy | zones | 2 | ours |" in md
    assert md.count("B1@") == 1                         # only the best timeout is reported


def test_an_interrupted_run_is_not_scored_and_starts_again_from_nothing(tmp_path, monkeypatch):
    grid.plan(str(tmp_path), ["factory_loop"], [2], ["zones"], [1], 1.0)
    d = tmp_path / "runs/factory_loop_r2_zones_s1"
    left = ("telemetry.jsonl", "applied.jsonl", "incidents.json", "alerts_ours.jsonl")
    for name in left:
        (d / name).write_text("{}\n")
    assert grid.score_grid(str(tmp_path), jobs=1, monitors=["ours"]) == []
    seen = []

    def fake_run(*_args, **_kwargs):
        seen.append(sorted(p.name for p in d.iterdir()))
        return type("R", (), {"returncode": 0})()

    monkeypatch.setattr(grid.subprocess, "run", fake_run)
    grid._run_one((str(d), 1, {"layout": "factory_loop", "robots": 2, "policy": "zones"}, "ros"))
    assert seen == [["run.sh", "schedule.json"]]


def test_best_timeout_is_chosen_per_layout():
    rows = [{"layout": "a", "monitor": "B1@10", "f1": "0.2"},
            {"layout": "a", "monitor": "B1@30", "f1": "0.6"},
            {"layout": "b", "monitor": "B1@10", "f1": "0.9"},
            {"layout": "b", "monitor": "B1@30", "f1": ""}]
    assert grid.best_timeouts(rows) == {("a", "B1"): "B1@30", ("b", "B1"): "B1@10"}


def test_mean_and_confidence_interval():
    m, ci = grid._mean_ci([1.0, 2.0, 3.0, None])
    assert m == 2.0 and 2.0 < ci < 2.6                  # t(0.975, 2) = 4.30, sd/sqrt(3) = 0.58
    assert grid._mean_ci([]) == (None, None)
    assert grid._mean_ci([0.5]) == (0.5, None)
