"""The experiment grid: plan the runs, run them, score every monitor, summarise.

    python -m fleet_bench.grid plan --out grid --layouts factory_loop narrow_aisle cross_dock \
        --robots 10 15 20 --policies zones priority --seeds 1-10
    python -m fleet_bench.grid run --out grid --jobs 8        # fast offline runner, no ROS
    python -m fleet_bench.grid run --out grid --jobs 2 --backend ros   # real ROS 2, real time
    python -m fleet_bench.grid score --out grid --jobs 8      # no ROS: label, detect, score
    python -m fleet_bench.grid summary --out grid             # grid/summary.md, summary.csv

plan writes grid/plan.json and, per run, grid/runs/<id>/schedule.json and run.sh. For every
(layout, robots, policy, seed) it makes one short run (an episode, EPISODE_S long) per
scenario S2 to S9 with that one incident in it, and one with none. Each starts from a fresh,
healthy fleet: in long runs a fleet often froze after an incident and never recovered, which
spoiled every later one. Each episode has its own order stream, start positions and timing.
Every (layout, robots, policy) also gets one fault-free "train" run, which B4 fits on.

run does every run that is not done yet. A run that was interrupted starts again from
nothing: what it left behind is deleted first, and score ignores runs that are not done. The default backend, fast, uses fleet_fastsim:
the real fleet code on a simulated clock, about 10 times faster than real time per job at
10 robots. The ros backend executes each run's run.sh: real ROS 2, real time, each job
under its own ROS_DOMAIN_ID. Both run the monitor with its recovery off (jam_fault_s:=0)
and write the same files.

score labels each episode (fleet_bench.labels), produces alerts for every monitor, and scores
a seed's episodes together (fleet_bench.score) into grid/results.csv, one row per seed and
monitor, and grid/scenarios.csv (detections per scenario). --jam-s sets how long a queue may
last before it is an incident; other values than the default go to results_q<value>.csv, to
show how much the choice matters. Monitors: V2 (the existing monitor's
events.jsonl), ours (fleet_bench.detector), B1 and B2 at each timeout in TIMEOUTS, B3, B4
and B5 (fleet_bench.baselines).

summary averages over seeds (mean and 95% confidence interval) per layout, policy and fleet
size. B1 and B2 are reported at the timeout with the best mean F1 per layout, so the
baselines are not set up to lose. With scipy installed it adds a paired Wilcoxon test of
each monitor against ours on per-run F1.
"""
import argparse
import csv
import json
import math
import os
import random
import subprocess
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

from . import baselines, detector
from .labels import JAM_S, label_run
from .scenarios import CATALOGUE, Injection, make_schedule
from .score import Alert, alerts_from_health_events, score
from .vda import read_jsonl

TIMEOUTS = (10.0, 30.0, 60.0)
METRICS = ("recall", "precision", "f1", "latency_median_s", "false_alarms_per_robot_hour",
           "classification_macro_f1", "root_cause_accuracy", "alerts_per_detected_incident",
           "peak_alerts_per_10min")
COOLDOWN_S = 120.0              # watched after the incident ends (as in fleet_fastsim.run)
WARMUP_S = 180.0                # healthy traffic first
ONSET_S = 120.0                 # the incident starts within this long after the warm-up
HOLD_S = (30.0, 90.0)           # and lasts this long
EPISODE_S = WARMUP_S + ONSET_S + HOLD_S[1] + COOLDOWN_S
EPISODE_GAP_S = 100000.0        # keeps a seed's episodes apart when they are scored together
NO_FAULT = "none"
EPISODES = (*(sid for sid, sc in CATALOGUE.items() if sc.ready), NO_FAULT)
# What a run and its scoring write. Not schedule.json or run.sh: those come from plan.
RUN_OUTPUTS = ("telemetry.jsonl", "privileged.jsonl", "events.jsonl", "applied.jsonl",
               "fastsim.json", "incidents.json", "done")


def _seeds(spec):
    out = []
    for part in spec:
        a, _, b = str(part).partition("-")
        out += list(range(int(a), int(b) + 1)) if b else [int(a)]
    return out


def run_id(layout, robots, policy, seed):
    return f"{layout}_r{robots}_{policy}_" + ("train" if seed is None else f"s{seed}")


# ---- plan ---------------------------------------------------------------------------------
RUN_SH = """#!/bin/bash
# {rid}: {layout}, {robots} robots, traffic:={policy}, {minutes:.0f} min. Needs ROS 2 sourced.
set -u
cd "$(dirname "$0")"
export ROS_DOMAIN_ID=${{ROS_DOMAIN_ID:-{domain}}}
ros2 launch fleet_bringup fleet.launch.py robots:={robots} layout:={layout} traffic:={policy} \\
    seed:={seed} start_offset:={offset} \\
    jam_fault_s:=0 control:=false alerts:=false metrics_port:=0 mqtt_host:=off \\
    > fleet.log 2>&1 &
FLEET=$!
sleep 15                                    # let the fleet come up
timeout {record_s:.0f} ros2 run fleet_sim bench_recorder --ros-args -p out_dir:=. \\
    > recorder.log 2>&1 &
REC=$!
{injector}
wait $REC
kill -INT $FLEET; sleep 10; kill $FLEET 2>/dev/null   # ros2 launch stops its nodes on SIGINT
[ -s telemetry.jsonl ] && touch done        # nothing recorded: not done, run it again
"""
INJECTOR = ("ros2 run fleet_sim bench_injector --ros-args -p schedule:=schedule.json "
            "-p out_dir:=. > injector.log 2>&1")


def episode_seed(seed, scenario):
    """A seed of its own for every (seed, scenario): orders, start positions, timing."""
    return 1000 * seed + EPISODES.index(scenario) + 1


def plan(out, layouts, robots, policies, seeds, scenarios=EPISODES, train_minutes=20.0):
    runs = []
    for layout in layouts:
        for n in robots:
            for policy in policies:
                group = run_id(layout, n, policy, None)
                runs.append(_plan_one(out, len(runs), group, group, layout, n, policy, None, "",
                                      0, train_minutes * 60.0))
                for seed in seeds:
                    group = run_id(layout, n, policy, seed)
                    runs += [_plan_one(out, len(runs) + k, f"{group}_{sc}", group, layout, n,
                                       policy, seed, sc, episode_seed(seed, sc), EPISODE_S)
                             for k, sc in enumerate(scenarios)]
    with open(os.path.join(out, "plan.json"), "w", encoding="utf-8") as f:
        json.dump({"runs": runs}, f, indent=1)
    return runs


def _plan_one(out, k, rid, group, layout, n, policy, seed, scenario, sim_seed, total_s):
    """Write one run's schedule.json and run.sh; returns its plan entry."""
    ids = [f"r{i}" for i in range(1, n + 1)]
    inj = []
    if scenario in CATALOGUE:
        window = WARMUP_S + ONSET_S + HOLD_S[1]
        inj = make_schedule(ids, window, sim_seed, per_hour=3600.0 / window, hold_s=HOLD_S,
                            warmup_s=WARMUP_S, cooldown_s=0.0, scenarios=[scenario])
    # duration_s leaves out the cooldown, which the runners add when there is an injection.
    duration = total_s - (COOLDOWN_S if inj else 0.0)
    offset = round(random.Random(sim_seed).random(), 4) if seed is not None else 0.0
    d = os.path.join(out, "runs", rid)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "schedule.json"), "w", encoding="utf-8") as f:
        json.dump({"robots": ids, "duration_s": duration, "seed": sim_seed,
                   "start_offset": offset, "injections": [i.to_dict() for i in inj]}, f, indent=1)
    sh = os.path.join(d, "run.sh")
    with open(sh, "w", encoding="utf-8") as f:
        f.write(RUN_SH.format(rid=rid, layout=layout, robots=n, policy=policy, seed=sim_seed,
                              offset=offset, minutes=total_s / 60.0, domain=1 + k % 200,
                              record_s=total_s,
                              injector=INJECTOR if inj else "# fault-free: no injector"))
    os.chmod(sh, 0o755)
    return {"id": rid, "group": group, "scenario": scenario, "layout": layout, "robots": n,
            "policy": policy, "seed": seed, "train": seed is None, "duration_s": total_s}


def _load_plan(out):
    with open(os.path.join(out, "plan.json"), encoding="utf-8") as f:
        return json.load(f)["runs"]


# ---- run ----------------------------------------------------------------------------------
def repo_root():
    """The repository checkout (for fleet_fastsim): $FLEET_REPO, or where this file lives."""
    root = os.environ.get("FLEET_REPO") or os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    if not os.path.isdir(os.path.join(root, "fleet_fastsim")):
        raise SystemExit(f"fleet_fastsim not found under {root}: set FLEET_REPO to the checkout")
    return root


def clear_outputs(d):
    """Delete what an interrupted run left in d; its schedule.json and run.sh stay."""
    for name in os.listdir(d):
        if name in RUN_OUTPUTS or (name.startswith("alerts_") and name.endswith(".jsonl")):
            os.remove(os.path.join(d, name))


def _run_one(args):
    d, domain, r, backend = args
    d = os.path.abspath(d)
    clear_outputs(d)
    if backend == "ros":
        env = {**os.environ, "ROS_DOMAIN_ID": str(domain)}
        return subprocess.run(["bash", os.path.join(d, "run.sh")], env=env,
                              check=False).returncode
    root = repo_root()
    env = {**os.environ, "PYTHONPATH": root + os.pathsep + os.environ.get("PYTHONPATH", "")}
    with open(os.path.join(d, "fastsim.log"), "w", encoding="utf-8") as log:
        return subprocess.run(
            [sys.executable, "-m", "fleet_fastsim.run", "--layout", r["layout"],
             "--robots", str(r["robots"]), "--traffic", r["policy"],
             "--schedule", os.path.join(d, "schedule.json"), "--out", d],
            env=env, cwd=root, stdout=log, stderr=subprocess.STDOUT, check=False).returncode


def run(out, jobs=1, only=None, backend="fast"):
    todo = [r for r in _load_plan(out)
            if not os.path.exists(os.path.join(out, "runs", r["id"], "done"))
            and (only is None or r["id"] in only)]
    print(f"{len(todo)} runs to do, {jobs} at a time")
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        args = [(os.path.join(out, "runs", r["id"]), 1 + k % 200, r, backend)
                for k, r in enumerate(todo)]
        for r, code in zip(todo, pool.map(_run_one, args), strict=True):
            print(f"{r['id']}: {'ok' if code == 0 else f'exit {code}'}")


# ---- score --------------------------------------------------------------------------------
def monitor_names():
    names = ["V2", "ours"]
    names += [f"B1@{t:g}" for t in TIMEOUTS] + [f"B2@{t:g}" for t in TIMEOUTS]
    return names + ["B3", "B4", "B5"]


def alerts_for(name, d, records, train_records=None):
    """Alert dicts from monitor `name` on run directory d."""
    if name == "V2":
        path = os.path.join(d, "events.jsonl")
        rows = read_jsonl(path) if os.path.exists(path) else []
        return [{"t": a.t, "robot": a.robot, "label": a.label, "root": a.root}
                for a in alerts_from_health_events(rows)]
    if name == "ours":
        return detector.detect(records)
    base, _, timeout = name.partition("@")
    params = {"timeout_s": float(timeout)} if timeout else {}
    return baselines.run_monitor(base, records, params, train_records)


def _score_group(args):
    """Score every monitor on one seed's episodes together (the times are laid end to end)."""
    out, runs, monitors, jam_s = args
    r = runs[0]
    train_dir = os.path.join(out, "runs", run_id(r["layout"], r["robots"], r["policy"], None))
    train = read_jsonl(os.path.join(train_dir, "telemetry.jsonl")) \
        if os.path.exists(os.path.join(train_dir, "done")) else None
    incidents, alerts = [], {m: [] for m in monitors}
    for k, ep in enumerate(runs):
        d = os.path.join(out, "runs", ep["id"])
        shift = k * EPISODE_GAP_S
        path = os.path.join(d, "applied.jsonl")
        applied = [Injection.from_dict(x) for x in read_jsonl(path)] \
            if os.path.exists(path) else []
        incs = label_run(read_jsonl(os.path.join(d, "privileged.jsonl")), applied, jam_s=jam_s)
        with open(os.path.join(d, "incidents.json"), "w", encoding="utf-8") as f:
            json.dump([i.to_dict() for i in incs], f, indent=1)
        incidents += [replace(i, iid=f"{ep['scenario']}/{i.iid}", start=i.start + shift,
                              end=i.end + shift) for i in incs]
        records = read_jsonl(os.path.join(d, "telemetry.jsonl"))
        for name in monitors:
            found = alerts_for(name, d, records, train)
            with open(os.path.join(d, f"alerts_{name}.jsonl"), "w", encoding="utf-8") as f:
                f.writelines(json.dumps(a) + "\n" for a in found)
            alerts[name] += [Alert(a["t"] + shift, a["robot"], a["label"], a["root"])
                             for a in found]
    rows, per_scenario = [], []
    head = {"run": r["group"], "layout": r["layout"], "robots": r["robots"],
            "policy": r["policy"], "seed": r["seed"]}
    for name in monitors:
        s = score(incidents, alerts[name], r["robots"],
                  sum(ep["duration_s"] for ep in runs) / 3600.0)
        rows.append({**head, "monitor": name, "incidents": s["incidents"],
                     "alerts": s["alerts"], **{m: s[m] for m in METRICS}})
        per_scenario += [{**head, "monitor": name, "scenario": sid, **c}
                         for sid, c in sorted(s["by_scenario"].items())]
    return rows, per_scenario


def _suffix(jam_s):
    return "" if jam_s == JAM_S else f"_q{jam_s:g}"


def score_grid(out, jobs=1, monitors=None, jam_s=JAM_S):
    monitors = monitors or monitor_names()
    groups = defaultdict(list)
    for r in _load_plan(out):
        if not r["train"]:
            groups[r["group"]].append(r)
    ready = [rs for rs in groups.values()
             if all(os.path.exists(os.path.join(out, "runs", r["id"], "done")) for r in rs)]
    if len(ready) < len(groups):
        print(f"{len(groups) - len(ready)} of {len(groups)} seeds have episodes that are not "
              "done: left out")
    rows, per_scenario = [], []
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        for a, b in pool.map(_score_group, [(out, rs, monitors, jam_s) for rs in ready]):
            rows += a
            per_scenario += b
    head = ["run", "layout", "robots", "policy", "seed", "monitor"]
    for name, fields, data in (
            ("results", [*head, "incidents", "alerts", *METRICS], rows),
            ("scenarios", [*head, "scenario", "incidents", "detected"], per_scenario)):
        path = os.path.join(out, f"{name}{_suffix(jam_s)}.csv")
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(data)
        print(f"{len(data)} rows -> {path}")
    return rows


# ---- summary ------------------------------------------------------------------------------
def _num(v):
    return None if v in ("", None, "None") else float(v)


def _mean_ci(xs):
    xs = [x for x in xs if x is not None]
    if not xs:
        return None, None
    m = sum(xs) / len(xs)
    if len(xs) < 2:
        return m, None
    sd = math.sqrt(sum((x - m) ** 2 for x in xs) / (len(xs) - 1))
    try:
        from scipy.stats import t as student
        k = student.ppf(0.975, len(xs) - 1)
    except ImportError:
        k = 1.96
    return m, k * sd / math.sqrt(len(xs))


def best_timeouts(rows):
    """{(layout, "B1"|"B2"): monitor name} with the best mean F1 per layout."""
    f1 = defaultdict(list)
    for r in rows:
        if "@" in r["monitor"] and _num(r["f1"]) is not None:
            f1[(r["layout"], r["monitor"])].append(_num(r["f1"]))
    best = {}
    for (layout, name), xs in f1.items():
        key = (layout, name.split("@")[0])
        mean = sum(xs) / len(xs)
        if key not in best or mean > best[key][1]:
            best[key] = (name, mean)
    return {k: v[0] for k, v in best.items()}


def summarise(rows):
    """[(group, monitor, {metric: (mean, ci)}, p_value_vs_ours)] for the report."""
    best = best_timeouts(rows)
    keep = [r for r in rows if "@" not in r["monitor"]
            or best.get((r["layout"], r["monitor"].split("@")[0])) == r["monitor"]]
    groups = defaultdict(lambda: defaultdict(list))
    for r in keep:
        groups[(r["layout"], r["policy"], int(r["robots"]))][r["monitor"]].append(r)
    try:
        from scipy.stats import wilcoxon
    except ImportError:
        wilcoxon = None
    out = []
    for g in sorted(groups):
        ours = {r["seed"]: _num(r["f1"]) for r in groups[g].get("ours", [])}
        for name in sorted(groups[g], key=lambda n: (n != "ours", n)):
            rs = groups[g][name]
            stats = {m: _mean_ci([_num(r[m]) for r in rs]) for m in METRICS}
            p = None
            if wilcoxon and name != "ours":
                pairs = [(ours[r["seed"]], _num(r["f1"])) for r in rs
                         if ours.get(r["seed"]) is not None and _num(r["f1"]) is not None]
                diffs = [a - b for a, b in pairs]
                if len(diffs) >= 5 and any(diffs):
                    p = float(wilcoxon([a for a, _ in pairs], [b for _, b in pairs]).pvalue)
            out.append((g, name, stats, p, len(rs)))
    return out


def _fmt(mc):
    m, ci = mc
    if m is None:
        return "–"
    return f"{m:.2f}" if ci is None else f"{m:.2f} ± {ci:.2f}"


def write_summary(out, rows=None, jam_s=JAM_S):
    if rows is None:
        with open(os.path.join(out, f"results{_suffix(jam_s)}.csv"), encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
    table = summarise(rows)
    shown = ("recall", "precision", "f1", "latency_median_s", "classification_macro_f1",
             "root_cause_accuracy", "alerts_per_detected_incident")
    lines = ["| Layout | Policy | Robots | Monitor | Runs | " + " | ".join(shown)
             + " | p vs ours (F1) |", "|" + "---|" * (6 + len(shown))]
    with open(os.path.join(out, f"summary{_suffix(jam_s)}.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["layout", "policy", "robots", "monitor", "runs",
                    *[f"{m}_{s}" for m in METRICS for s in ("mean", "ci95")], "p_vs_ours"])
        for (layout, policy, n), name, stats, p, k in table:
            w.writerow([layout, policy, n, name, k,
                        *[x for m in METRICS for x in stats[m]], p])
            lines.append(f"| {layout} | {policy} | {n} | {name} | {k} | "
                         + " | ".join(_fmt(stats[m]) for m in shown)
                         + f" | {'–' if p is None else f'{p:.3g}'} |")
    with open(os.path.join(out, f"summary{_suffix(jam_s)}.md"), "w", encoding="utf-8") as f:
        f.write("Mean ± 95% CI over seeds. B1/B2 at the best timeout per layout.\n\n")
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


# ---- CLI ----------------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan")
    p.add_argument("--out", required=True)
    p.add_argument("--layouts", nargs="+", default=["factory_loop", "narrow_aisle", "cross_dock"])
    p.add_argument("--robots", nargs="+", type=int, default=[10, 15, 20])
    p.add_argument("--policies", nargs="+", default=["zones", "priority"])
    p.add_argument("--seeds", nargs="+", default=["1-10"])
    p.add_argument("--scenarios", nargs="+", default=list(EPISODES), choices=EPISODES)
    r = sub.add_parser("run")
    r.add_argument("--out", required=True)
    r.add_argument("--jobs", type=int, default=1)
    r.add_argument("--only", nargs="*")
    r.add_argument("--backend", choices=["fast", "ros"], default="fast")
    s = sub.add_parser("score")
    s.add_argument("--out", required=True)
    s.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    s.add_argument("--monitors", nargs="*")
    s.add_argument("--jam-s", type=float, default=JAM_S)
    m = sub.add_parser("summary")
    m.add_argument("--out", required=True)
    m.add_argument("--jam-s", type=float, default=JAM_S)
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        runs = plan(a.out, a.layouts, a.robots, a.policies, _seeds(a.seeds),
                    a.scenarios)
        real = [x for x in runs if not x["train"]]
        hours = sum(x["duration_s"] for x in runs) / 3600.0
        print(f"{len(real)} episodes + {len(runs) - len(real)} fault-free train runs, "
              f"{hours:.0f} simulated hours -> {a.out}/plan.json")
    elif a.cmd == "run":
        run(a.out, a.jobs, set(a.only) if a.only else None, a.backend)
    elif a.cmd == "score":
        score_grid(a.out, a.jobs, a.monitors, a.jam_s)
    else:
        write_summary(a.out, jam_s=a.jam_s)


if __name__ == "__main__":
    sys.exit(main())
