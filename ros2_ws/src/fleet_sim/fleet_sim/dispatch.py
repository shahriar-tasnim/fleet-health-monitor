"""The fleet manager: makes transport orders and hands them to robots. No ROS.

Orders follow the factory's flow: raw stock from the racks to a CNC cell, machined parts
from a CNC cell to a packing bench, packed orders from a bench to shipping. An idle robot
gets the waiting order whose pickup is the shortest drive ahead of it (orders that have
waited long get a bonus, so none is left behind). A robot whose
battery is low gets sent to a free charging pad instead.
"""
import random
from collections import deque
from dataclasses import dataclass, field

from fleet_sim import factory_map as fm

RACKS = ["RACK-A", "RACK-B", "RACK-C", "RACK-D"]
CNCS = ["CNC-1", "CNC-2"]
PACKS = ["PACK-1", "PACK-2", "PACK-3"]
FLOWS = [  # (cargo, pickups, drop-offs, weight)
    ("raw stock", RACKS, CNCS, 3),
    ("machined part", CNCS, PACKS, 3),
    ("packed order", PACKS, ["SHIP"], 2),
    ("spare parts", RACKS, PACKS, 1),
]
RESEND_S = 2.0          # re-send a job if the robot has not taken it by then
AGE_BONUS_M_PER_S = 0.5 # an order waiting a minute counts as 30 m closer: none waits forever


@dataclass
class Task:
    task_id: str
    kind: str           # "deliver" or "charge"
    cargo: str
    pickup: str
    dropoff: str
    created: float = 0.0
    assigned: float = 0.0
    sent: float = 0.0


@dataclass
class RobotView:
    state: str = "idle"
    task_id: str = ""
    carrying: bool = False
    plan_node: str = "SW"
    battery: float = 100.0
    seen: float = 0.0
    task: Task = None
    picked_up: bool = False
    log: list = field(default_factory=list)


class Dispatcher:
    def __init__(self, seed=1, charge_below=50.0, lost_after_s=5.0):
        self.rng = random.Random(seed)
        self.charge_below = charge_below
        self.lost_after_s = lost_after_s
        self.robots = {}
        self.orders = deque()
        self.count = 0
        self.delivered = 0
        self.charges = 0

    # ---- inputs ---------------------------------------------------------------------------
    def on_status(self, rid, state, task_id, carrying, plan_node, battery, now):
        """A robot reported in. Returns log lines about anything that happened."""
        logs = []
        r = self.robots.get(rid)
        if r is None:
            r = self.robots[rid] = RobotView()
            logs.append(f"{rid} joined the fleet")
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
                    logs.append(f"{rid} delivered {t.cargo} to {t.dropoff} "
                                f"({t.task_id}, {took:.0f} s)")
                else:
                    self.charges += 1
                    logs.append(f"{rid} charged, back to work ({battery:.0f}%)")
                r.task, r.picked_up = None, False
        return logs

    # ---- every half second ----------------------------------------------------------------
    def tick(self, now):
        """Returns (tasks to send, log lines)."""
        send, logs = [], []
        for rid in sorted(self.robots):
            r = self.robots[rid]
            if now - r.seen > self.lost_after_s:
                logs.append(self._lose(rid, r))
                del self.robots[rid]
        while len(self.orders) < 2 * len(self.robots) + 3:
            self.orders.append(self._new_order(now))
        for rid in sorted(self.robots, key=_robot_order):
            r = self.robots[rid]
            if r.task is None and r.state == "idle":
                task = self._choose(rid, r, now)
                if task is None:
                    continue
                r.task, r.picked_up = task, False
                task.assigned = task.sent = now
                send.append((rid, task))
                if task.kind == "charge":
                    logs.append(f"{rid} battery {r.battery:.0f}%: sent to charge at {task.dropoff}")
                else:
                    logs.append(f"{task.task_id} {task.cargo}: {task.pickup} -> {task.dropoff}, "
                                f"assigned to {rid}")
            elif r.task is not None and r.task_id != r.task.task_id and now - r.task.sent > RESEND_S:
                r.task.sent = now                  # robot has not taken it yet: send again
                send.append((rid, r.task))
        return send, logs

    def summary(self, now, since):
        minutes = max((now - since) / 60.0, 1e-9)
        states = [r.state for r in self.robots.values()]
        charging = sum(s in ("to_charger", "charging", "leaving_dock") for s in states)
        working = sum(s in ("to_pickup", "loading", "to_dropoff", "unloading") for s in states)
        return (f"{self.delivered} orders delivered in {minutes:.1f} min "
                f"({self.delivered / minutes:.1f}/min) | working {working}, charging {charging}, "
                f"idle {len(states) - working - charging} | {len(self.orders)} orders waiting")

    # ---- helpers --------------------------------------------------------------------------
    def _new_order(self, now):
        cargo, pickups, dropoffs, _ = self.rng.choices(FLOWS, weights=[f[3] for f in FLOWS])[0]
        self.count += 1
        return Task(f"O{self.count:04d}", "deliver", cargo, self.rng.choice(pickups),
                    self.rng.choice(dropoffs), created=now)

    def _busy_pads(self):
        return {r.task.dropoff for r in self.robots.values()
                if r.task is not None and r.task.kind == "charge"}

    def _choose(self, rid, r, now):
        if r.battery < self.charge_below:
            pad = fm.free_pad(self._busy_pads())
            if pad is not None:
                self.count += 1
                return Task(f"C{self.count:04d}", "charge", "", "", pad, created=now)
        if not self.orders or r.plan_node not in fm.LANE_INDEX:
            return None
        best = min(self.orders, key=lambda o: fm.lane_distance(r.plan_node, o.pickup)
                   - AGE_BONUS_M_PER_S * (now - o.created))
        self.orders.remove(best)
        return best

    def _lose(self, rid, r):
        t = r.task
        if t is None:
            return f"{rid} lost contact"
        if t.kind == "deliver" and not r.picked_up:
            self.orders.appendleft(t)
            return f"{rid} lost contact: {t.task_id} goes back in the queue"
        if t.kind == "deliver":
            return f"{rid} lost contact while carrying {t.cargo} ({t.task_id} stranded)"
        return f"{rid} lost contact at the charger"


def _robot_order(rid):
    return (len(rid), rid)                      # r2 before r10
