"""The experiment grid: plan the runs, run them, score every monitor, summarise.

    python -m fleet_bench.grid plan --out grid --layouts factory_loop narrow_aisle cross_dock \
        --robots 10 15 20 --policies zones priority --seeds 1-10 --hours 2
    python -m fleet_bench.grid run --out grid --jobs 8        # fast offline runner, no ROS
    python -m fleet_bench.grid run --out grid --jobs 2 --backend ros   # real ROS 2, real time
    python -m fleet_bench.grid score --out grid --jobs 8      # no ROS: label, detect, score
    python -m fleet_bench.grid summary --out grid             # grid/summary.md, summary.csv

plan writes grid/plan.json and, per run, grid/runs/<id>/schedule.json and run.sh. Every
(layout, robots, policy) also gets one fault-free "train" run, which B4 fits on.

run does every run that is not done yet. A run that was interrupted starts again from
nothing: what it left behind is deleted first, and score ignores runs that are not done. The default backend, fast, uses fleet_fastsim:
the real fleet code on a simulated clock, about 10 times faster than real time per job at
10 robots. The ros backend executes each run's run.sh: real ROS 2, real time, each job
under its own ROS_DOMAIN_ID. Both run the monitor with its recovery off (jam_fault_s:=0)
and write the same files.

score labels each run (fleet_bench.labels), produces alerts for every monitor, and scores
them (fleet_bench.score) into grid/results.csv. Monitors: V2 (the existing monitor's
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
import subprocess
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor

from . import baselines, detector
from .labels import Incident, label_run
from .scenarios import Injection, make_schedule
from .score import Alert, alerts_from_health_events, score
from .vda import read_jsonl

TIMEOUTS = (10.0, 30.0, 60.0)
METRICS = ("recall", "precision", "f1", "latency_median_s", "false_alarms_per_robot_hour",
           "classification_macro_f1", "root_cause_accuracy", "alerts_per_detected_incident",
           "peak_alerts_per_10min")
COOLDOWN_S = 120.0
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


def plan(out, layouts, robots, policies, seeds, hours, per_hour=6.0, train_minutes=20.0):
    runs = []
    for layout in layouts:
        for n in robots:
            for policy in policies:
                for seed in [None, *seeds]:
                    rid = run_id(layout, n, policy, seed)
                    ids = [f"r{i}" for i in range(1, n + 1)]
                    duration = (train_minutes * 60.0) if seed is None else hours * 3600.0
                    inj = [] if seed is None else make_schedule(ids, duration, seed, per_hour)
                    d = os.path.join(out, "runs", rid)
                    os.makedirs(d, exist_ok=True)
                    with open(os.path.join(d, "schedule.json"), "w", encoding="utf-8") as f:
                        json.dump({"robots": ids, "duration_s": duration, "seed": seed or 0,
                                   "injections": [i.to_dict() for i in inj]}, f, indent=1)
                    sh = os.path.join(d, "run.sh")
                    with open(sh, "w", encoding="utf-8") as f:
                        f.write(RUN_SH.format(
                            rid=rid, layout=layout, robots=n, policy=policy,
                            minutes=duration / 60.0, domain=1 + len(runs) % 200,
                            record_s=duration + (COOLDOWN_S if inj else 0.0),
                            injector=INJECTOR if inj else "# fault-free: no injector"))
                    os.chmod(sh, 0o755)
                    runs.append({"id": rid, "layout": layout, "robots": n, "policy": policy,
                                 "seed": seed, "train": seed is None, "duration_s": duration})
    with open(os.path.join(out, "plan.json"), "w", encoding="utf-8") as f:
        json.dump({"runs": runs}, f, indent=1)
    return runs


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


def _score_one(args):
    out, r, monitors = args
    d = os.path.join(out, "runs", r["id"])
    if r["train"] or not os.path.exists(os.path.join(d, "done")):
        return []                                       # not run yet, or interrupted
    inc_path = os.path.join(d, "incidents.json")
    if not os.path.exists(inc_path):
        applied = [Injection.from_dict(x) for x in read_jsonl(os.path.join(d, "applied.jsonl"))] \
            if os.path.exists(os.path.join(d, "applied.jsonl")) else []
        incs = label_run(read_jsonl(os.path.join(d, "privileged.jsonl")), applied)
        with open(inc_path, "w", encoding="utf-8") as f:
            json.dump([i.to_dict() for i in incs], f, indent=1)
    with open(inc_path, encoding="utf-8") as f:
        incidents = [Incident.from_dict(x) for x in json.load(f)]
    records = read_jsonl(os.path.join(d, "telemetry.jsonl"))
    train_dir = os.path.join(out, "runs", run_id(r["layout"], r["robots"], r["policy"], None))
    train_path = os.path.join(train_dir, "telemetry.jsonl")
    train = read_jsonl(train_path) if os.path.exists(os.path.join(train_dir, "done")) else None
    rows = []
    for name in monitors:
        alerts = alerts_for(name, d, records, train)
        with open(os.path.join(d, f"alerts_{name}.jsonl"), "w", encoding="utf-8") as f:
            f.writelines(json.dumps(a) + "\n" for a in alerts)
        s = score(incidents, [Alert(a["t"], a["robot"], a["label"], a["root"]) for a in alerts],
                  r["robots"], r["duration_s"] / 3600.0)
        rows.append({"run": r["id"], "layout": r["layout"], "robots": r["robots"],
                     "policy": r["policy"], "seed": r["seed"], "monitor": name,
                     "incidents": s["incidents"], "alerts": s["alerts"],
                     **{m: s[m] for m in METRICS}})
    return rows


def score_grid(out, jobs=1, monitors=None):
    monitors = monitors or monitor_names()
    runs = _load_plan(out)
    rows = []
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        for part in pool.map(_score_one, [(out, r, monitors) for r in runs]):
            rows += part
    path = os.path.join(out, "results.csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["run", "layout", "robots", "policy", "seed", "monitor",
                                          "incidents", "alerts", *METRICS])
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} rows -> {path}")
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


def write_summary(out, rows=None):
    if rows is None:
        with open(os.path.join(out, "results.csv"), encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
    table = summarise(rows)
    shown = ("recall", "precision", "f1", "latency_median_s", "classification_macro_f1",
             "root_cause_accuracy", "alerts_per_detected_incident")
    lines = ["| Layout | Policy | Robots | Monitor | Runs | " + " | ".join(shown)
             + " | p vs ours (F1) |", "|" + "---|" * (6 + len(shown))]
    with open(os.path.join(out, "summary.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["layout", "policy", "robots", "monitor", "runs",
                    *[f"{m}_{s}" for m in METRICS for s in ("mean", "ci95")], "p_vs_ours"])
        for (layout, policy, n), name, stats, p, k in table:
            w.writerow([layout, policy, n, name, k,
                        *[x for m in METRICS for x in stats[m]], p])
            lines.append(f"| {layout} | {policy} | {n} | {name} | {k} | "
                         + " | ".join(_fmt(stats[m]) for m in shown)
                         + f" | {'–' if p is None else f'{p:.3g}'} |")
    with open(os.path.join(out, "summary.md"), "w", encoding="utf-8") as f:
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
    p.add_argument("--hours", type=float, default=2.0)
    p.add_argument("--per-hour", type=float, default=6.0)
    r = sub.add_parser("run")
    r.add_argument("--out", required=True)
    r.add_argument("--jobs", type=int, default=1)
    r.add_argument("--only", nargs="*")
    r.add_argument("--backend", choices=["fast", "ros"], default="fast")
    s = sub.add_parser("score")
    s.add_argument("--out", required=True)
    s.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    s.add_argument("--monitors", nargs="*")
    m = sub.add_parser("summary")
    m.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        runs = plan(a.out, a.layouts, a.robots, a.policies, _seeds(a.seeds), a.hours,
                    a.per_hour)
        real = [x for x in runs if not x["train"]]
        hours = sum(x["duration_s"] for x in runs) / 3600.0
        print(f"{len(real)} runs + {len(runs) - len(real)} fault-free train runs, "
              f"{hours:.0f} simulated hours -> {a.out}/plan.json")
    elif a.cmd == "run":
        run(a.out, a.jobs, set(a.only) if a.only else None, a.backend)
    elif a.cmd == "score":
        score_grid(a.out, a.jobs, a.monitors)
    else:
        write_summary(a.out)


if __name__ == "__main__":
    sys.exit(main())
