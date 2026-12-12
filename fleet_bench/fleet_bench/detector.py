"""Reference detector: finds and explains stuck robots from telemetry alone. No ROS imports.

    python -m fleet_bench.detector --telemetry telemetry.jsonl --out alerts.jsonl

It reads only the VDA 5050-shaped state records (fleet_bench.vda): pose, velocity, the
`driving` flag, battery and safetyState. It never sees blocked_by, zone claims or routes, so
it works the same whatever traffic planner the fleet runs.

How it works, every `tick_s` of telemetry time:

1. Robot state. Stopped means speed under `stop_speed` for `stop_s`. Silent means no record
   for `silent_s` while the rest of the fleet still reports.
2. Normal traffic direction. A coarse grid of the floor keeps the average direction robots
   drive in each cell, learned as the run goes (nothing from the map or the planner).
3. Inferred wait-for graph. A stopped robot waits for the nearest robot in front of it
   (within `ahead_m` and `ahead_cos`). If no robot is in front but one nearby is moving, it
   is giving way: normal traffic. Otherwise it heads its own queue.
4. Incidents, each raised once, on the robot to blame:
   - comms_loss: the robot went silent.
   - estop: safetyState reports an E-stop (robots stopping nearby join the same incident).
   - single_fault: told to drive but not moving (`stall_s`); a sudden battery drop or a
     battery going below `battery_low_pct` (off by default); or the head of a queue stopped facing against the normal traffic
     direction.
   - deadlock: a cycle in the wait-for graph that lasts `cycle_s`. Blame goes to the robot
     in the cycle that faces most against the normal traffic direction.
   - livelock: a robot that keeps moving but gets nowhere (`loop_window_s`).
   - obstruction: the head of a queue (or a lone robot) stopped for `obstruction_s` with
     nothing in front, not charging and not giving way.
   Congestion (a queue whose head is moving, or giving way) raises nothing.

A new alert is held back while an active incident already covers the robot (it is its root,
or it waits on it through the graph), so one incident gives one alert.
"""
import argparse
import json
import math
import time
from collections import defaultdict, deque
from dataclasses import asdict, dataclass

from .scenarios import COMMS_LOSS, DEADLOCK, ESTOP, LIVELOCK, OBSTRUCTION, SINGLE_FAULT
from .vda import read_jsonl


@dataclass
class Config:
    tick_s: float = 0.5
    stop_speed: float = 0.03        # m/s: slower than this is stopped
    stop_s: float = 1.0             # stopped this long before it counts
    silent_s: float = 3.0           # no report for this long: comms_loss (2 Hz telemetry)
    ahead_m: float = 1.2            # a robot this close in front is what we wait for
    ahead_cos: float = 0.5          # "in front": within 60 degrees of our heading
    yield_m: float = 2.0            # a moving robot this close: we may be giving way to it
    stall_s: float = 5.0            # told to drive but not moving
    battery_drop_pct: float = 10.0  # battery falls this much between two reports
    battery_low_pct: float = 0.0    # or goes below this (0 = off: in the sim, healthy robots
                                    # queueing for the dock often go below 20 %)
    cycle_s: float = 10.0           # wait-for cycle lasting this long: deadlock
    obstruction_s: float = 15.0     # head of a queue stopped this long for no visible reason
    against_cos: float = -0.3       # facing against traffic: heading . flow below this
    loop_window_s: float = 20.0     # livelock: over this window ...
    loop_path_m: float = 1.0        # ... drove at least this far ...
    loop_net_m: float = 0.4         # ... but ended up no further than this from the start
    flow_cell_m: float = 0.5
    flow_min_speed: float = 0.1
    clear_s: float = 5.0            # an incident ends this long after its cause clears
    rearm_s: float = 60.0           # after an inferred incident ends, its root raises no new
                                    # inferred one this long (direct evidence always raises)
    yield_memory_s: float = 10.0    # gave way this recently: still giving way
    wrong_way_tau_s: float = 3.0    # time constant of the "drives against traffic" average
    estop_join_m: float = 5.0       # E-stops this close to an active one are the same incident
    loop_join_m: float = 3.0        # livelocks this close to an active one are the same incident


@dataclass
class _Robot:
    t: float = -1.0
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    speed: float = 0.0
    driving: bool = False
    estop: bool = False
    battery: float = 100.0
    battery_prev: float = 100.0
    stopped_since: float = None
    stalled_since: float = None
    track: deque = None             # (t, x, y, path) for the livelock window
    path: float = 0.0               # path length driven so far
    heading_vs_flow: float = 0.0    # recent average of (direction driven . normal traffic)
    yielded_at: float = -1e9
    seen_t: float = -1.0            # previous record's time
    low: bool = False               # battery below battery_low_pct        # last time it was stopped giving way to moving traffic


class _Incident:
    def __init__(self, label, root, t):
        self.label, self.root, self.start, self.last_seen = label, root, t, t
        self.members = {root}


class Detector:
    """Feed telemetry records in time order with feed(); alerts come back as dicts."""

    def __init__(self, config=None):
        self.c = config or Config()
        self.robots = {}
        self.flow = defaultdict(lambda: [0.0, 0.0])
        self.incidents = []             # active ones
        self.ended = {}                 # root -> when its last incident ended
        self.alerts = []
        self.next_tick = None
        self.last_t = None
        self.ticks = 0
        self.tick_cpu_s = 0.0           # time spent in tick(), for the cost metric

    # ---- input --------------------------------------------------------------------------
    def feed(self, rec):
        t = float(rec["timestamp"])
        if self.next_tick is None:
            self.next_tick = t
        out = []
        while t >= self.next_tick:
            out += self.tick(self.next_tick)
            self.next_tick += self.c.tick_s
        self._update(rec, t)
        self.last_t = t
        return out

    def _update(self, rec, t):
        rid = rec["serialNumber"]
        r = self.robots.get(rid)
        if r is None:
            r = self.robots[rid] = _Robot(track=deque())
        pos, vel = rec["agvPosition"], rec["velocity"]
        x, y = float(pos["x"]), float(pos["y"])
        if r.track:
            r.path += math.dist((r.x, r.y), (x, y))
        r.track.append((t, x, y, r.path))
        while r.track and r.track[0][0] < t - self.c.loop_window_s:
            r.track.popleft()
        r.t, r.x, r.y, r.theta = t, x, y, float(pos["theta"])
        r.speed = math.hypot(float(vel["vx"]), float(vel["vy"]))
        r.driving = bool(rec.get("driving"))
        r.estop = rec.get("safetyState", {}).get("eStop", "NONE") != "NONE"
        battery = float(rec["batteryState"]["batteryCharge"])
        r.battery_prev, r.battery = (r.battery if r.seen_t >= 0 else battery), battery
        if r.speed < self.c.stop_speed:
            r.stopped_since = t if r.stopped_since is None else r.stopped_since
        else:
            r.stopped_since = None
        if r.driving and r.speed < self.c.stop_speed:
            r.stalled_since = t if r.stalled_since is None else r.stalled_since
        else:
            r.stalled_since = None
        if r.speed > self.c.flow_min_speed:
            ux, uy = float(vel["vx"]) / r.speed, float(vel["vy"]) / r.speed
            cell = self.flow[self._cell(x, y)]
            fn = math.hypot(*cell)
            if fn > 1e-6:                   # how this robot drives compared with the others
                k = min(1.0, (t - r.seen_t) / self.c.wrong_way_tau_s) if r.seen_t >= 0 else 0.0
                r.heading_vs_flow += k * ((ux * cell[0] + uy * cell[1]) / fn - r.heading_vs_flow)
            cell[0] += ux
            cell[1] += uy
        r.seen_t = t
        low = r.battery < self.c.battery_low_pct
        if r.battery_prev - r.battery >= self.c.battery_drop_pct or (low and not r.low):
            self._raise(SINGLE_FAULT, rid, t, check_covered=False, direct=True)
        r.low = low

    def _cell(self, x, y):
        s = self.c.flow_cell_m
        return math.floor(x / s), math.floor(y / s)

    # ---- helpers ------------------------------------------------------------------------
    def _against(self, r):
        """How much the robot goes with normal traffic (1) or against it (-1): the lower of
        how it drove recently and how it faces now where it stands."""
        fx, fy = self.flow.get(self._cell(r.x, r.y), (0.0, 0.0))
        n = math.hypot(fx, fy)
        facing = (math.cos(r.theta) * fx + math.sin(r.theta) * fy) / n if n > 1e-6 else 0.0
        return min(facing, r.heading_vs_flow)

    def _stopped(self, r, now):
        return r.stopped_since is not None and now - r.stopped_since >= self.c.stop_s

    def _waits_for(self, rid, live, now):
        """The robot `rid` waits for, "yield" if it gives way to moving traffic, or None."""
        r = live[rid]
        best, best_d = None, self.c.ahead_m
        hx, hy = math.cos(r.theta), math.sin(r.theta)
        moving_near = False
        for oid, o in live.items():
            if oid == rid:
                continue
            d = math.dist((r.x, r.y), (o.x, o.y))
            if d < 1e-6:
                continue
            if d < self.c.yield_m and o.speed >= self.c.stop_speed:
                moving_near = True
            if d < best_d and ((o.x - r.x) * hx + (o.y - r.y) * hy) / d >= self.c.ahead_cos:
                best, best_d = oid, d
        if best is not None:
            return best
        return "yield" if moving_near else None

    # ---- incidents ----------------------------------------------------------------------
    def _covered(self, rid, edges):
        """True if an active incident already explains robot `rid`."""
        seen, cur = set(), rid
        while cur and cur not in seen:
            seen.add(cur)
            for inc in self.incidents:
                if cur in inc.members:
                    return True
            cur = edges.get(cur)
        return False

    def _raise(self, label, root, t, members=(), edges=None, check_covered=True, direct=False):
        """Open an incident and return its alert, unless one already covers it.

        direct: the robot itself shows it (silent, E-stop, stalled, battery drop), so the
        re-arm hold-off after an earlier incident does not apply."""
        if check_covered and self._covered(root, edges or {}):
            for inc in self.incidents:
                if root in inc.members:
                    inc.last_seen = t
            return None
        for inc in self.incidents:
            if inc.root == root and inc.label == label:
                inc.last_seen = t
                return None
        if not direct and t - self.ended.get(root, -1e9) < self.c.rearm_s:
            return None                        # the same trouble coming back: no new alert
        inc = _Incident(label, root, t)
        inc.members |= set(members)
        self.incidents.append(inc)
        alert = {"t": round(t, 3), "robot": root, "label": label, "root": root}
        self.alerts.append(alert)
        return alert

    def _join(self, label, rid, t, radius):
        """Join robot `rid` to an active incident of `label` near it. True if joined."""
        r = self.robots[rid]
        for inc in self.incidents:
            root = self.robots.get(inc.root)
            if inc.label == label and root and math.dist((r.x, r.y), (root.x, root.y)) <= radius:
                inc.members.add(rid)
                inc.last_seen = t
                return True
        return False

    # ---- the tick -----------------------------------------------------------------------
    def tick(self, now):
        t0 = time.process_time()
        try:
            return self._tick(now)
        finally:
            self.ticks += 1
            self.tick_cpu_s += time.process_time() - t0

    def _tick(self, now):
        before = len(self.alerts)
        c = self.c
        newest = max((r.t for r in self.robots.values()), default=-1.0)
        silent = {rid for rid, r in self.robots.items()
                  if now - r.t >= c.silent_s and newest - r.t >= c.silent_s}
        live = {rid: r for rid, r in self.robots.items() if rid not in silent}

        for rid in silent:
            self._raise(COMMS_LOSS, rid, now, check_covered=False, direct=True)

        stopped = {rid for rid, r in live.items() if self._stopped(r, now)}
        edges = {}
        for rid in stopped:
            w = self._waits_for(rid, live, now)
            if w == "yield":
                live[rid].yielded_at = now
            elif w is None and now - live[rid].yielded_at < c.yield_memory_s:
                w = "yield"                    # traffic just went by: still our turn to wait
            if w is not None:
                edges[rid] = w
        real = {a: b for a, b in edges.items() if b != "yield"}

        for rid in sorted(live):
            r = live[rid]
            if r.estop:
                if not self._join(ESTOP, rid, now, c.estop_join_m):
                    self._raise(ESTOP, rid, now, check_covered=False, direct=True)
            elif r.stalled_since is not None and now - r.stalled_since >= c.stall_s:
                self._raise(SINGLE_FAULT, rid, now, check_covered=False, direct=True)

        self._cycles(real, stopped, live, now)
        self._livelocks(live, now, real)
        self._heads(real, edges, stopped, live, now)
        self._expire(now, silent, stopped, live)
        return self.alerts[before:]

    def _cycles(self, real, stopped, live, now):
        done = set()
        for start in sorted(real):
            path, cur = [], start
            while cur in real and cur not in path and cur not in done:
                path.append(cur)
                cur = real[cur]
            done.update(path)
            if cur not in path:
                continue
            ring = path[path.index(cur):]
            since = max(live[rid].stopped_since for rid in ring)
            if now - since < self.c.cycle_s:
                continue
            root = min(ring, key=lambda rid: (self._against(live[rid]), rid))
            self._raise(DEADLOCK, root, now, members=ring, edges={})

    def _livelocks(self, live, now, real):
        c = self.c
        for rid in sorted(live):
            r = live[rid]
            if len(r.track) < 2 or r.track[-1][0] - r.track[0][0] < c.loop_window_s - c.tick_s:
                continue
            _t0, x0, y0, p0 = r.track[0]
            path = r.track[-1][3] - p0
            far = max(math.dist((x0, y0), (x, y)) for _, x, y, _ in r.track)
            if path >= c.loop_path_m and far <= c.loop_net_m and r.driving \
                    and not self._join(LIVELOCK, rid, now, c.loop_join_m):
                self._raise(LIVELOCK, rid, now, edges=real)

    def _heads(self, real, edges, stopped, live, now):
        """Robots that head a queue, or stand alone, stopped with nothing in front."""
        c = self.c
        for rid in sorted(stopped):
            if rid in edges:
                continue                       # waits for someone, or gives way
            r = live[rid]
            if r.estop or r.driving or r.battery > r.battery_prev:
                continue                       # E-stop / stall handled above; charging
            if now - r.stopped_since < c.obstruction_s:
                continue
            if self._against(r) < c.against_cos:
                self._raise(SINGLE_FAULT, rid, now, edges=real)
            else:
                self._raise(OBSTRUCTION, rid, now, edges=real)

    def _expire(self, now, silent, stopped, live):
        c = self.c
        for inc in self.incidents:
            r = self.robots.get(inc.root)
            if inc.label == COMMS_LOSS:
                active = inc.root in silent
            elif inc.label == ESTOP:
                active = any(self.robots[m].estop for m in inc.members if m in self.robots)
            elif inc.label == LIVELOCK:
                active = False                 # kept alive by _livelocks via last_seen
            else:
                active = r is not None and inc.root in stopped
            if active:
                inc.last_seen = now
        for i in self.incidents:
            if now - i.last_seen >= c.clear_s:
                self.ended[i.root] = now
        self.incidents = [i for i in self.incidents if now - i.last_seen < c.clear_s]

    def finish(self):
        return list(self.alerts)


def detect(records, config=None, stats=None):
    """All alerts for a run's telemetry records (any order). Pass a dict as `stats` to get
    the number of ticks and the mean CPU time per tick (ms) back in it."""
    det = Detector(config)
    for rec in sorted(records, key=lambda r: (float(r["timestamp"]), r["serialNumber"])):
        det.feed(rec)
    if det.last_t is not None:
        det.tick(det.last_t + det.c.tick_s)
    if stats is not None:
        stats.update(ticks=det.ticks,
                     cpu_ms_per_tick=1000.0 * det.tick_cpu_s / det.ticks if det.ticks else None)
    return det.finish()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--telemetry", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--config", help="JSON file overriding Config fields")
    ap.add_argument("--print-config", action="store_true")
    a = ap.parse_args(argv)
    cfg = Config()
    if a.config:
        with open(a.config, encoding="utf-8") as f:
            cfg = Config(**{**asdict(cfg), **json.load(f)})
    if a.print_config:
        print(json.dumps(asdict(cfg), indent=1))
    stats = {}
    alerts = detect(read_jsonl(a.telemetry), cfg, stats)
    with open(a.out, "w", encoding="utf-8") as f:
        f.writelines(json.dumps(al) + "\n" for al in alerts)
    print(f"{len(alerts)} alerts -> {a.out} ({stats['ticks']} ticks, "
          f"{stats['cpu_ms_per_tick'] or 0:.3f} ms CPU per tick)")


if __name__ == "__main__":
    main()
