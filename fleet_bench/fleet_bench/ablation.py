"""Ablation study: the detector with one part switched off at a time. No ROS imports.

    python -m fleet_bench.ablation --out grid --jobs 4     # after `grid score`

It replays the telemetry a grid has already recorded, so every variant sees exactly the same
episodes, and scores against the incidents.json that `grid score` left. Thresholds stay as
they are in detector.Config. Writes grid/ablation.csv with one row per seed and variant, in
the same columns as grid/results.csv. "full" is the unchanged detector, as a check.

Variants (what is switched off, and what happens instead):

    no_flow       the flow field: the robot of a cycle that stopped first gets the blame
    no_yield      the giving-way rule: a stopped robot with nobody in front heads a queue
    no_graph      the wait-for edges: no queues, no cycles; giving way is still recognised
    no_cycle      the deadlock rule
    no_livelock   the livelock rule
    no_direct     direct evidence: silence, E-stops and battery drops
    no_grouping   covering and joining: every robot can raise its own alert
    no_rearm      the 60 s hold-off after an incident on the same robot
"""
import argparse
import csv
import json
import os
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

from .detector import Config, Detector
from .grid import EPISODE_GAP_S, METRICS, _load_plan
from .labels import Incident
from .score import Alert, score
from .vda import read_jsonl


class NoFlow(Detector):
    def _against(self, r):
        return r.stopped_since


class NoYield(Detector):
    def _waits_for(self, rid, live, now):
        w = super()._waits_for(rid, live, now)
        return None if w == "yield" else w


class NoGraph(Detector):
    """Nobody counts as being in front of anybody (no distance is below 0)."""

    def __init__(self, config=None):
        super().__init__(replace(config or Config(), ahead_m=0.0))


class NoCycle(Detector):
    def _cycles(self, real, stopped, live, now):
        pass


class NoLivelock(Detector):
    def _livelocks(self, live, now, real):
        pass


class NoDirect(Detector):
    def _raise(self, *args, direct=False, **kw):
        return None if direct else super()._raise(*args, direct=direct, **kw)


class NoGrouping(Detector):
    def _covered(self, rid, edges):
        return False

    def _join(self, label, rid, t, radius):
        return False


class NoRearm(Detector):
    def __init__(self, config=None):
        super().__init__(replace(config or Config(), rearm_s=0.0))


VARIANTS = {"full": Detector, "no_flow": NoFlow, "no_yield": NoYield, "no_graph": NoGraph,
            "no_cycle": NoCycle, "no_livelock": NoLivelock, "no_direct": NoDirect,
            "no_grouping": NoGrouping, "no_rearm": NoRearm}


def detect(records, variant):
    """Alerts of a variant. `records` must be sorted as detector.detect sorts them."""
    det = VARIANTS[variant]()
    for rec in records:
        det.feed(rec)
    if det.last_t is not None:
        det.tick(det.last_t + det.c.tick_s)
    return det.finish()


def _one_seed(args):
    out, runs = args
    incidents, alerts = [], {v: [] for v in VARIANTS}
    for k, ep in enumerate(runs):
        d, shift = os.path.join(out, "runs", ep["id"]), k * EPISODE_GAP_S
        with open(os.path.join(d, "incidents.json"), encoding="utf-8") as f:
            incs = [Incident.from_dict(x) for x in json.load(f)]
        incidents += [replace(i, iid=f"{ep['scenario']}/{i.iid}", start=i.start + shift,
                              end=i.end + shift) for i in incs]
        records = sorted(read_jsonl(os.path.join(d, "telemetry.jsonl")),
                         key=lambda r: (float(r["timestamp"]), r["serialNumber"]))
        for v in VARIANTS:
            alerts[v] += [Alert(a["t"] + shift, a["robot"], a["label"], a["root"])
                          for a in detect(records, v)]
    r = runs[0]
    hours = sum(ep["duration_s"] for ep in runs) / 3600.0
    rows = []
    for v in VARIANTS:
        s = score(incidents, alerts[v], r["robots"], hours)
        rows.append({"run": r["group"], "layout": r["layout"], "robots": r["robots"],
                     "policy": r["policy"], "seed": r["seed"], "monitor": v,
                     "incidents": s["incidents"], "alerts": s["alerts"],
                     **{m: s[m] for m in METRICS}})
    return rows


def run(out, jobs=1):
    groups = defaultdict(list)
    for r in _load_plan(out):
        if not r["train"]:
            groups[r["group"]].append(r)
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        rows = [r for rs in pool.map(_one_seed, [(out, g) for g in groups.values()])
                for r in rs]
    path = os.path.join(out, "ablation.csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} rows -> {path}")
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", required=True, help="a scored grid directory")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    a = ap.parse_args(argv)
    run(a.out, a.jobs)


if __name__ == "__main__":
    main()
