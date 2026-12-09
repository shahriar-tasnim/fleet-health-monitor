"""Compare dispatch policies on a simple fleet model. No ROS, no MuJoCo.

    python -m fleet_sim.benchmark                       # all layouts, v1 and v2, 30 min
    python -m fleet_sim.benchmark --minutes 10 --layouts factory_loop --csv out.csv

Each robot drives the layout's routes at a fixed speed, loads and unloads for DWELL_S, waits
if another robot is working at the same station, drains its battery while driving and
standing, and charges on a pad. Idle robots roam the loop as in the real sim. The
dispatcher is the real fleet_sim.dispatch.Dispatcher. Traffic between robots on the lane is
not modelled, so absolute rates are higher than in MuJoCo; the model is for comparing
policies on the same orders (same seed).
"""
import argparse
import csv
import itertools
import statistics
import sys

from fleet_sim import factory_map as fm
from fleet_sim.dispatch import (
    DRAIN_DRIVE_PCT_S,
    DRAIN_IDLE_PCT_S,
    DWELL_S,
    Dispatcher,
)
from fleet_sim.faults import LOW_BATTERY_PCT
from fleet_sim.tasks import CHARGE_FULL_PCT, CHARGE_RATE_PCT_S

STEP_S = 0.5
SPEED_M_PER_S = 0.44        # cruise speed of the simulated AMR
LOW_PCT = 30.0              # "running low" for the fleet-wide low-battery measure


class ModelRobot:
    def __init__(self, rid, node):
        self.rid, self.node = rid, node
        self.queue = []         # nodes still to drive through
        self.left_m = 0.0       # metres left to the head of the queue
        self.state, self.task, self.carrying = "idle", None, False
        self.task_id = ""       # current job, or the last one finished (as TaskStatus)
        self.battery = 100.0
        self.dwell = 0.0
        self.dead = False

    @property
    def plan_node(self):
        return self.queue[0] if self.queue else self.node

    def go(self, path):
        keep = self.queue[:1]
        self.queue = keep + [n for n in path if not keep or n != keep[0]]
        if not keep and self.queue:
            self.left_m = fm.GRAPH[self.node][self.queue[0]]


def _route(start, to):
    return [] if start == to else fm.route(start, to)


def run(layout, policy, robots=10, minutes=30.0, seed=1):
    """One run. Returns a dict of results."""
    fm.use(layout)
    d = Dispatcher(seed=seed, policy=policy)
    starts = [n for n, _ in fm.LANE]
    fleet = [ModelRobot(f"r{i + 1}", starts[(i * len(starts)) // robots]) for i in range(robots)]
    working = {}                # station -> robot id loading or unloading there
    low_s = below_low_fault_s = 0.0
    min_battery = 100.0
    steps = int(minutes * 60 / STEP_S)
    for k in range(steps):
        now = k * STEP_S
        for r in fleet:
            _step(r, working)
            min_battery = min(min_battery, r.battery)
        if sum(r.battery < LOW_PCT for r in fleet) >= 2:
            low_s += STEP_S
        below_low_fault_s += STEP_S * sum(r.battery < LOW_BATTERY_PCT for r in fleet)
        for r in fleet:
            d.on_status(r.rid, r.state, r.task_id, r.carrying,
                        r.plan_node, r.battery, now)
        send, _ = d.tick(now)
        for rid, task in send:
            r = next(x for x in fleet if x.rid == rid)
            if task.kind in ("deliver", "charge") and r.state == "idle" and not r.dead:
                r.task, r.task_id = task, task.task_id
                if task.kind == "charge":
                    r.state = "to_charger"
                    r.go(_route(r.plan_node, task.dropoff))
                else:
                    r.state = "to_pickup"
                    r.go(_route(r.plan_node, task.pickup))
    lead = d.lead_times or [float("nan")]
    rush = d.rush_lead_times or [float("nan")]
    return {
        "layout": layout, "policy": policy, "seed": seed, "robots": robots, "minutes": minutes,
        "delivered": d.delivered,
        "per_10_min": round(d.delivered / minutes * 10, 1),
        "mean_lead_s": round(statistics.fmean(lead), 1),
        "max_lead_s": round(max(lead), 1),
        "rush_mean_lead_s": round(statistics.fmean(rush), 1),
        "charges": d.charges,
        "min_battery_pct": round(min_battery, 1),
        "s_with_2plus_below_30": low_s,
        "robot_s_below_15": below_low_fault_s,
        "dead_robots": sum(r.dead for r in fleet),
    }


def _step(r, working):
    if r.dead:
        return
    driving = bool(r.queue) and r.state not in ("loading", "unloading", "charging")
    if r.state == "charging":
        r.battery = min(100.0, r.battery + CHARGE_RATE_PCT_S * STEP_S)
        if r.battery >= CHARGE_FULL_PCT:
            r.state = "leaving_dock"
            r.go(fm.dock_out_path(r.node))
        return
    r.battery -= (DRAIN_DRIVE_PCT_S if driving else DRAIN_IDLE_PCT_S) * STEP_S
    if r.battery <= 0.0:
        r.battery, r.dead = 0.0, True
        if working.get(r.node) == r.rid:
            del working[r.node]
        return
    if r.state in ("loading", "unloading"):
        r.dwell -= STEP_S
        if r.dwell <= 0:
            working.pop(r.node, None)
            if r.state == "loading":
                r.carrying, r.state = True, "to_dropoff"
                r.go(_route(r.node, r.task.dropoff))
            else:
                r.carrying, r.state, r.task = False, "idle", None
        return
    if driving:
        travel = SPEED_M_PER_S * STEP_S
        while r.queue and travel > 0:
            if travel < r.left_m:
                r.left_m -= travel
                travel = 0
            else:
                travel -= r.left_m
                r.node = r.queue.pop(0)
                r.left_m = fm.GRAPH[r.node][r.queue[0]] if r.queue else 0.0
        if r.queue:
            return
    _arrive(r, working)


def _arrive(r, working):
    if r.state in ("to_pickup", "to_dropoff"):
        target = r.task.pickup if r.state == "to_pickup" else r.task.dropoff
        if r.node != target:
            r.go(_route(r.node, target))
            return
        if working.get(target) not in (None, r.rid):
            return                                  # someone is working here: wait
        working[target] = r.rid
        r.state = "loading" if r.state == "to_pickup" else "unloading"
        r.dwell = DWELL_S
    elif r.state == "to_charger":
        if r.node == r.task.dropoff:
            r.state = "charging"
        else:
            r.go(_route(r.node, r.task.dropoff))
    elif r.state == "leaving_dock":
        r.state, r.task = "idle", None
    elif r.state == "idle":
        r.go(fm.roam_path(r.node))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--layouts", nargs="*", default=fm.available())
    p.add_argument("--policies", nargs="*", default=["v1", "v2"])
    p.add_argument("--seeds", nargs="*", type=int, default=[1, 2, 3, 4, 5, 6])
    p.add_argument("--robots", type=int, default=10)
    p.add_argument("--minutes", type=float, default=30.0)
    p.add_argument("--csv", default="")
    a = p.parse_args(argv)
    rows = [run(lay, pol, a.robots, a.minutes, seed)
            for lay, seed, pol in itertools.product(a.layouts, a.seeds, a.policies)]
    if a.csv:
        with open(a.csv, "w", newline="") as out:
            _write(out, rows)
    else:
        _write(sys.stdout, rows)
    return rows


def _write(out, rows):
    w = csv.DictWriter(out, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)


if __name__ == "__main__":
    main()
