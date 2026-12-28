"""The experiment grid: plan, score and summary (run needs ROS, so it is not tested here)."""
import json
import math
import os

from fleet_bench.vda import privileged_record, state_record

from fleet_bench import grid


def test_plan_writes_one_short_run_per_seed_and_scenario(tmp_path):
    runs = grid.plan(str(tmp_path), ["factory_loop"], [10], ["zones", "priority"], [1, 2])
    assert len(runs) == 2 * (1 + 2 * 9)                 # a train run, then S2 to S9 and "none"
    eps = [r for r in runs if r["group"] == "factory_loop_r10_zones_s1"]
    assert [r["scenario"] for r in eps] == ["S2", "S3", "S4", "S5", "S6", "S7", "S8", "S9", "none"]

    def sched(rid):
        return json.loads((tmp_path / "runs" / rid / "schedule.json").read_text())

    seeds, offsets = set(), set()
    for r in eps:
        s = sched(r["id"])
        seeds.add(s["seed"])
        offsets.add(s["start_offset"])
        if r["scenario"] == "none":
            assert s["injections"] == [] and s["duration_s"] == grid.EPISODE_S
            continue
        (i,) = s["injections"]
        assert i["sid"] == r["scenario"]
        assert grid.WARMUP_S <= i["t_on"] < i["t_off"] <= s["duration_s"]
        assert s["duration_s"] + grid.COOLDOWN_S == r["duration_s"] == grid.EPISODE_S
    assert len(seeds) == len(offsets) == 9              # every episode starts differently
    assert sched("factory_loop_r10_zones_train")["injections"] == []
    sh = (tmp_path / "runs/factory_loop_r10_priority_s2_S4/run.sh").read_text()
    assert "traffic:=priority" in sh and "jam_fault_s:=0" in sh and "bench_injector" in sh
    assert "seed:=2003" in sh
    assert "bench_injector" not in (tmp_path / "runs/factory_loop_r10_zones_train/run.sh") \
        .read_text()
    assert os.access(tmp_path / "runs/factory_loop_r10_zones_s1_S4/run.sh", os.X_OK)
    assert grid._seeds(["1-3", "7"]) == [1, 2, 3, 7]


def _write(path, rows):
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


def _toy_episode(root, name, stall):
    """r1 stalls from t=60 to t=120 if `stall`; r2 drives round a circle."""
    d = root / "runs" / name
    d.mkdir(parents=True)
    tel, priv = [], []
    for k in range(400):
        t = k / 2
        stalled = stall and 60 <= t < 120
        tel.append(state_record("r1", t, k, 0.0 if stalled else 0.34 * t % 5, 0.0, 0.0,
                                0.0 if stalled else 0.34, 0.0, 0.0, 80.0, not stalled, False))
        w = 0.34 / 3.0
        tel.append(state_record("r2", t, k, 20 + 3 * math.cos(w * t), 3 * math.sin(w * t),
                                w * t + math.pi / 2, 0.0, 0.0, 0.0, 80.0, True, False))
        priv += [privileged_record("r1", t, "", -1.0, False, 0.0, 0.0),
                 privileged_record("r2", t, "", -1.0, False, 20.0, 0.0)]
    _write(d / "telemetry.jsonl", tel)
    _write(d / "privileged.jsonl", priv)
    if stall:
        _write(d / "applied.jsonl", [{"iid": "i001", "sid": "S4", "label": "single_robot_stop",
                                      "fault": "MOTOR_STALL", "robots": ["r1"], "t_on": 60.0,
                                      "t_off": 120.0, "zone_radius_m": 0.0, "pick": 0}])
    (d / "done").touch()
    return d


def test_a_seeds_episodes_are_scored_together(tmp_path):
    group = "toy_r2_zones_s1"
    d = _toy_episode(tmp_path, f"{group}_S4", True)
    _toy_episode(tmp_path, f"{group}_none", False)
    (tmp_path / "plan.json").write_text(json.dumps({"runs": [
        {"id": f"{group}_{sc}", "group": group, "scenario": sc, "layout": "toy", "robots": 2,
         "policy": "zones", "seed": 1, "train": False, "duration_s": 200.0}
        for sc in ("S4", "none")]}))
    rows = grid.score_grid(str(tmp_path), jobs=1, monitors=["ours", "B1@10", "B1@30", "B3"])
    assert len(rows) == 4                               # one per monitor, not per episode
    by = {r["monitor"]: r for r in rows}
    assert by["ours"]["incidents"] == 1
    assert by["ours"]["recall"] == 1.0 and by["ours"]["root_cause_accuracy"] == 1.0
    assert (d / "incidents.json").exists() and (d / "alerts_B3.jsonl").exists()
    assert "S4,1,1" in (tmp_path / "scenarios.csv").read_text()
    grid.write_summary(str(tmp_path))
    md = (tmp_path / "summary.md").read_text()
    assert "| toy | zones | 2 | ours |" in md
    assert md.count("B1@") == 1                         # only the best timeout is reported
    grid.score_grid(str(tmp_path), jobs=1, monitors=["ours"], jam_s=60.0)
    assert (tmp_path / "results_q60.csv").exists()      # next to the main results, not over them


def test_an_interrupted_run_is_not_scored_and_starts_again_from_nothing(tmp_path, monkeypatch):
    grid.plan(str(tmp_path), ["factory_loop"], [2], ["zones"], [1], ["S4"])
    d = tmp_path / "runs/factory_loop_r2_zones_s1_S4"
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
