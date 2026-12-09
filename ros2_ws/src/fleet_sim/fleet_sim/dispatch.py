"""The fleet manager: makes transport orders and hands them to robots. No ROS.

Orders follow the active layout's flows (factory_map.FLOWS, from the layout file): in the
factory, raw stock from the racks to a CNC cell, machined parts from a CNC cell to a packing
bench, packed orders from a bench to shipping. About one order in ten is a rush order.

Two policies:

- "v2" (default): every half second the free robots and the waiting orders are matched
  fleet-wide, cheapest pair first. A pair costs the drive to the pickup, minus a bonus for
  orders that have waited (none is left behind) and for rush orders, plus a penalty for
  stations other robots are already heading to. A robot only takes an order if its battery,
  after the job and the drive back to the dock, stays above RESERVE_PCT; each robot's drain
  rate is measured from its own reports. Charging is scheduled for the fleet: a robot
  charges when no job is safe for it or it is below CHARGE_FLOOR_PCT, and when a pad is free
  the lowest robot in the fleet tops up early (below TOPUP_BELOW_PCT), so robots never all
  run low at once.
- "v1": the V1 rules, kept as the benchmark baseline. Each idle robot takes the order whose
  pickup is nearest (with the same age bonus) and goes to charge below `charge_below`.

The dispatcher also listens to the health monitor: a FAULTED or OFFLINE robot gets no new
work, and its order goes back to the front of the queue for the next free robot. If it
was already carrying the part, the order is re-picked: the new robot fetches a fresh one.
"""
import random
from collections import deque
from dataclasses import dataclass, field

from fleet_sim import factory_map as fm

RESEND_S = 2.0          # re-send a job if the robot has not taken it by then
UNAVAILABLE = ("FAULTED", "OFFLINE")   # health states that get no work
DELIVERING = ("to_pickup", "loading", "to_dropoff", "unloading")
AGE_BONUS_M_PER_S = 0.5 # an order waiting a minute counts as 30 m closer: none waits forever
CHARGING = ("to_charger", "charging", "leaving_dock")

# v2 dispatch and charging
AGE_V2 = 0.1            # v2 age bonus: an order waiting 5 min counts as 30 m closer
RUSH_SHARE = 0.1        # share of new orders that are rush orders
RUSH_BONUS_M = 15.0     # a rush order counts as this much closer
BUSY_STATION_M = 3.0    # penalty per robot already heading to the same pickup
RESERVE_PCT = 20.0      # never plan a job that would leave less than this at the dock
CHARGE_FLOOR_PCT = 45.0 # always charge below this, if a pad is free
TOPUP_BELOW_PCT = 65.0  # the fleet's lowest robot tops up below this when a pad is free
DRIVE_M_PER_S = 0.4     # planning speed (cruise is ~0.44 m/s; turns and queues slow it)
DWELL_S = 3.0           # loading or unloading time (as in tasks.py)
DRAIN_DRIVE_PCT_S = 0.10   # starting guess for drain while driving (robot_node, drain_rate 1)
DRAIN_IDLE_PCT_S = 0.02    # drain while standing still
DRAIN_LEARN = 0.2          # weight of each new drain measurement


@dataclass
class Task:
    task_id: str
    kind: str           # "deliver" or "charge"
    cargo: str
    pickup: str
    dropoff: str
    created: float = 0.0
    priority: str = "normal"   # "normal" or "rush" (dispatcher only; robots do not need it)
    assigned: float = 0.0
    sent: float = 0.0


@dataclass
class RobotView:
    state: str = "idle"
    task_id: str = ""
    carrying: bool = False
    plan_node: str = ""
    battery: float = 100.0
    seen: float = 0.0
    task: Task = None
    picked_up: bool = False
    lost: bool = False
    cancel_sent: float = 0.0
    drain: float = DRAIN_DRIVE_PCT_S   # measured %/s while driving
    last_battery: float = None
    last_seen: float = None
    log: list = field(default_factory=list)


class Dispatcher:
    def __init__(self, seed=1, charge_below=50.0, lost_after_s=5.0, policy="v2",
                 reserve_pct=RESERVE_PCT, rush_share=RUSH_SHARE):
        if policy not in ("v1", "v2"):
            raise ValueError(f"unknown dispatch policy {policy!r}")
        self.rng = random.Random(seed)
        self.policy = policy
        self.reserve_pct = reserve_pct
        self.rush_share = rush_share
        self.charge_below = charge_below
        self.lead_times = []        # created -> delivered, seconds, per delivered order
        self.rush_lead_times = []
        self._dist = {}             # (layout, from, to) -> metres
        self.lost_after_s = lost_after_s
        self.robots = {}
        self.orders = deque()
        self.count = 0
        self.delivered = 0
        self.charges = 0
        self.health = {}            # robot_id -> state from the health monitor

    # ---- inputs ---------------------------------------------------------------------------
    def on_status(self, rid, state, task_id, carrying, plan_node, battery, now):
        """A robot reported in. Returns log lines about anything that happened."""
        logs = []
        r = self.robots.get(rid)
        if r is None:
            r = self.robots[rid] = RobotView()
            logs.append(f"{rid} joined the fleet")
        if r.lost:
            r.lost = False
            logs.append(f"{rid} reconnected" + (f", still on {r.task.task_id}" if r.task else ""))
        self._learn_drain(r, state, battery, now)
        r.state, r.task_id, r.carrying = state, task_id, carrying
        r.plan_node, r.battery, r.seen = plan_node, battery, now
        t = r.task
        if t is not None and task_id == t.task_id:
            if t.kind == "deliver" and carrying and not r.picked_up:
                r.picked_up = True
                logs.append(f"{rid} picked up {t.cargo} at {t.pickup} ({t.task_id})")
            elif t.kind == "charge" and state == "charging" and not r.picked_up:
                r.picked_up = True
                logs.append(f"{rid} charging at {t.dropoff}, battery {battery:.0f}%")
            elif state == "idle":
                took = now - t.assigned
                if t.kind == "deliver":
                    self.delivered += 1
                    self.lead_times.append(now - t.created)
                    if t.priority == "rush":
                        self.rush_lead_times.append(now - t.created)
                    logs.append(f"{rid} delivered {t.cargo} to {t.dropoff} "
                                f"({t.task_id}, {took:.0f} s)")
                else:
                    self.charges += 1
                    logs.append(f"{rid} charged, back to work ({battery:.0f}%)")
                r.task, r.picked_up = None, False
        return logs

    def on_health(self, rid, state):
        """The health monitor's view of a robot (from /fleet/summary). Returns log lines."""
        before = self.health.get(rid)
        self.health[rid] = state
        if before in UNAVAILABLE and state not in UNAVAILABLE and rid in self.robots:
            return [f"{rid} is {state} again: back in service"]
        return []

    # ---- every half second ----------------------------------------------------------------
    def tick(self, now):
        """Returns (tasks to send, log lines)."""
        send, logs = [], []
        for rid in sorted(self.robots):
            r = self.robots[rid]
            if now - r.seen > self.lost_after_s and not r.lost:
                r.lost = True                      # keep its record: it may come back
                logs.append(self._lose(rid, r, send))
            elif self.health.get(rid) in UNAVAILABLE and r.task is not None \
                    and r.task.kind == "deliver":
                logs.append(f"{rid} is {self.health[rid]}: " + self._take_back(rid, r, send, now))
            elif r.task is None and r.task_id.startswith("O") and r.state in DELIVERING \
                    and not r.lost and now - r.cancel_sent > RESEND_S:
                r.cancel_sent = now                # still on an order we took back: tell it again
                send.append((rid, Task(r.task_id, "cancel", "", "", "")))
        while len(self.orders) < 2 * sum(not r.lost for r in self.robots.values()) + 3:
            self.orders.append(self._new_order(now))
        if self.policy == "v1":
            self._assign_v1(now, send, logs)
        else:
            self._assign_v2(now, send, logs)
        for rid in sorted(self.robots, key=_robot_order):
            r = self.robots[rid]
            if not r.lost and r.task is not None and r.task_id != r.task.task_id \
                    and now - r.task.sent > RESEND_S:
                r.task.sent = now                  # robot has not taken it yet: send again
                send.append((rid, r.task))
        return send, logs

    def summary(self, now, since):
        minutes = max((now - since) / 60.0, 1e-9)
        states = [r.state for r in self.robots.values() if not r.lost]
        charging = sum(s in ("to_charger", "charging", "leaving_dock") for s in states)
        working = sum(s in ("to_pickup", "loading", "to_dropoff", "unloading") for s in states)
        return (f"{self.delivered} orders delivered in {minutes:.1f} min "
                f"({self.delivered / minutes:.1f}/min) | working {working}, charging {charging}, "
                f"idle {len(states) - working - charging} | {len(self.orders)} orders waiting")

    # ---- helpers --------------------------------------------------------------------------
    def _new_order(self, now):
        flows = fm.FLOWS                         # (cargo, pickups, drop-offs, weight)
        cargo, pickups, dropoffs, _ = self.rng.choices(flows, weights=[f[3] for f in flows])[0]
        self.count += 1
        rush = self.rng.random() < self.rush_share
        return Task(f"O{self.count:04d}", "deliver", cargo, self.rng.choice(pickups),
                    self.rng.choice(dropoffs), created=now,
                    priority="rush" if rush else "normal")

    def _busy_pads(self):
        return {r.task.dropoff for r in self.robots.values()
                if r.task is not None and r.task.kind == "charge"}

    def _free(self, r, rid):
        return (not r.lost and r.task is None and r.state == "idle"
                and self.health.get(rid) not in UNAVAILABLE)

    def _give(self, rid, r, task, now, send, logs):
        r.task, r.picked_up = task, False
        task.assigned = task.sent = now
        send.append((rid, task))
        if task.kind == "charge":
            logs.append(f"{rid} battery {r.battery:.0f}%: sent to charge at {task.dropoff}")
        else:
            rush = " (rush)" if task.priority == "rush" else ""
            logs.append(f"{task.task_id}{rush} {task.cargo}: {task.pickup} -> {task.dropoff}, "
                        f"assigned to {rid}")

    def _charge_task(self, now):
        pad = fm.free_pad(self._busy_pads())
        if pad is None:
            return None
        self.count += 1
        return Task(f"C{self.count:04d}", "charge", "", "", pad, created=now)

    # ---- v1: nearest pickup, charge below a fixed level -----------------------------------
    def _assign_v1(self, now, send, logs):
        for rid in sorted(self.robots, key=_robot_order):
            r = self.robots[rid]
            if self._free(r, rid):
                task = self._choose_v1(r, now)
                if task is not None:
                    self._give(rid, r, task, now, send, logs)

    def _choose_v1(self, r, now):
        if r.battery < self.charge_below:
            task = self._charge_task(now)
            if task is not None:
                return task
        if not self.orders or r.plan_node not in fm.POINTS:
            return None
        best = min(self.orders, key=lambda o: self._distance(r.plan_node, o.pickup)
                   - AGE_BONUS_M_PER_S * (now - o.created))
        self.orders.remove(best)
        return best

    # ---- v2: fleet-wide matching, battery-aware, scheduled charging -----------------------
    def _assign_v2(self, now, send, logs):
        free = [rid for rid in sorted(self.robots, key=_robot_order)
                if self._free(self.robots[rid], rid) and self.robots[rid].plan_node in fm.POINTS]
        for rid in sorted(free, key=lambda i: self.robots[i].battery):     # lowest first
            r = self.robots[rid]
            if self._should_charge(rid, r):
                task = self._charge_task(now)
                if task is None:
                    break                                  # dock full: try again next tick
                self._give(rid, r, task, now, send, logs)
                free.remove(rid)
        heading = {}
        for r in self.robots.values():
            if r.task is not None and r.task.kind == "deliver" and not r.picked_up:
                heading[r.task.pickup] = heading.get(r.task.pickup, 0) + 1
        while free and self.orders:
            best = None
            for rid in free:
                r = self.robots[rid]
                for o in self.orders:
                    if not self._safe(r, o):
                        continue
                    cost = (self._distance(r.plan_node, o.pickup)
                            - AGE_V2 * (now - o.created)
                            - (RUSH_BONUS_M if o.priority == "rush" else 0.0)
                            + BUSY_STATION_M * heading.get(o.pickup, 0))
                    if best is None or cost < best[0]:
                        best = (cost, rid, o)
            if best is None:
                break                                      # no safe job for anyone free
            _, rid, o = best
            self.orders.remove(o)
            heading[o.pickup] = heading.get(o.pickup, 0) + 1
            self._give(rid, self.robots[rid], o, now, send, logs)
            free.remove(rid)

    def _should_charge(self, rid, r):
        if r.battery < CHARGE_FLOOR_PCT:
            return True
        if self.orders and not any(self._safe(r, o) for o in self.orders):
            return True                                    # no job it can safely finish
        if r.battery < TOPUP_BELOW_PCT:                    # early top-up: only when the dock
            live = [(i, o) for i, o in self.robots.items() if not o.lost]   # is idle, and
            if any(o.state in CHARGING or (o.task is not None and o.task.kind == "charge")
                   for _, o in live):
                return False
            return r.battery <= min(o.battery for _, o in live)   # only the lowest robot
        return False

    def _safe(self, r, o):
        """True if robot `r` can do order `o` and still reach the dock above the reserve."""
        return r.battery - self.need_pct(r, o) >= self.reserve_pct

    def need_pct(self, r, o):
        """Battery (%) robot `r` is expected to use for order `o` and the drive to the dock."""
        metres = (self._distance(r.plan_node, o.pickup) + self._distance(o.pickup, o.dropoff)
                  + self._to_dock(o.dropoff))
        return metres / DRIVE_M_PER_S * r.drain + 2 * DWELL_S * DRAIN_IDLE_PCT_S

    def forecast(self, rid, seconds):
        """Battery (%) robot `rid` is expected to have after driving for `seconds`."""
        r = self.robots[rid]
        return max(0.0, r.battery - r.drain * seconds)

    def _to_dock(self, node):
        pads = [self._distance(node, p) for p in fm.PADS]
        return min(pads) if pads else 0.0

    def _distance(self, a, b):
        key = (fm.ACTIVE, a, b)
        if key not in self._dist:
            try:
                self._dist[key] = fm.lane_distance(a, b)
            except ValueError:
                self._dist[key] = float("inf")
        return self._dist[key]

    def _learn_drain(self, r, state, battery, now):
        """Update the robot's measured drain rate while it drives (not charging)."""
        if r.last_seen is not None and state in ("to_pickup", "to_dropoff") \
                and r.state == state:
            dt, drop = now - r.last_seen, r.last_battery - battery
            if dt > 0.2 and 0.0 <= drop < 5.0:             # skip charging and fault jumps
                rate = min(1.0, max(0.01, drop / dt))
                r.drain += DRAIN_LEARN * (rate - r.drain)
        r.last_battery, r.last_seen = battery, now

    def _lose(self, rid, r, send):
        t = r.task
        if t is None:
            return f"{rid} lost contact"
        if t.kind == "deliver":
            return f"{rid} lost contact: " + self._take_back(rid, r, send, r.seen)
        return f"{rid} lost contact at the charger"

    def _take_back(self, rid, r, send, now):
        """Give a broken-down robot's order to the next free robot. Returns a log line."""
        t = r.task
        carried = r.picked_up
        self.orders.appendleft(t)              # front of the queue, and it is already old
        send.append((rid, Task(t.task_id, "cancel", "", "", "")))   # in case it hears us
        r.task, r.picked_up, r.cancel_sent = None, False, now
        if carried:
            return (f"it was carrying {t.cargo}; {t.task_id} is re-picked at {t.pickup} "
                    f"by the next free robot")
        return f"{t.task_id} goes back in the queue"


def _robot_order(rid):
    return (len(rid), rid)                      # r2 before r10
