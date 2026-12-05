"""One robot's job: where it is going, what it carries, and how to drive there. No ROS.

A job is either a delivery (drive to the pickup station, load, drive to the drop-off
station, unload) or a charge (drive into the dock, charge on a pad, drive out). With no
job the robot keeps driving round the lane, so it never blocks anyone.
"""
import math

from fleet_sim import factory_map as fm
from fleet_sim.route import drive_to

DWELL_S = 3.0               # loading or unloading time at a station
CHARGE_FULL_PCT = 95.0      # leave the charger at this battery level
CHARGE_RATE_PCT_S = 4.0     # charging speed (fast, so the demo keeps moving)


class TaskRunner:
    def __init__(self, start_fraction=0.0):
        x, y, yaw, previous = fm.lane_start(start_fraction)
        self.start_pose = (x, y, yaw)
        self.last_node = previous   # last node reached; new plans start after it
        self.queue = []             # node names still to drive to, in order
        self.state = "idle"         # idle, to_pickup, loading, to_dropoff, unloading,
                                    # to_charger, charging, leaving_dock
        self.task_id = self.kind = self.cargo = self.pickup = self.dropoff = ""
        self.carrying = False
        self.dwell_until = 0.0

    # ---- what the dispatcher sees -------------------------------------------------------
    @property
    def plan_node(self):
        """The node the next plan starts from: where we are heading, or where we stopped."""
        return self.queue[0] if self.queue else self.last_node

    @property
    def destination(self):
        return {"to_pickup": self.pickup, "loading": self.pickup,
                "to_dropoff": self.dropoff, "unloading": self.dropoff,
                "to_charger": self.dropoff, "charging": self.dropoff,
                "leaving_dock": "DOCK-OUT"}.get(self.state, "")

    # ---- taking a job ---------------------------------------------------------------------
    def assign(self, task_id, kind, cargo, pickup, dropoff):
        """Start a job. Ignored (returns False) while busy, or if we already took this one."""
        if self.state != "idle" or task_id == self.task_id:
            return False
        self.task_id, self.kind, self.cargo = task_id, kind, cargo
        self.pickup, self.dropoff = pickup, dropoff
        target = dropoff if kind == "charge" else pickup
        start = self.plan_node
        keep = self.queue[:1]                 # finish driving to the node we are heading for
        if start == target:
            rest = []
        elif kind == "charge":
            rest = fm.dock_in_path(start, target)
        else:
            rest = fm.lane_path(start, target)
        self.queue = keep + rest
        self.state = "to_charger" if kind == "charge" else "to_pickup"
        return True

    def cancel(self, task_id):
        """Drop a delivery we have not picked up yet (the dispatcher gave it to someone else)."""
        if task_id != self.task_id or self.state not in ("to_pickup", "loading"):
            return False
        self.state = "idle"
        self.queue = self.queue[:1]               # finish the stretch we are on, then roam
        return True

    # ---- driving --------------------------------------------------------------------------
    def command(self, x, y, yaw, range_m, now, battery_pct, others=()):
        """Wheel speeds (left, right). others: [(x, y), ...] of the other robots."""
        if self.state in ("loading", "unloading"):
            if now < self.dwell_until:
                return 0.0, 0.0
            self._finish_dwell()
        if self.state == "charging":
            if battery_pct < CHARGE_FULL_PCT:
                return 0.0, 0.0
            self.state = "leaving_dock"
            self.queue = fm.dock_out_path(self.last_node)
        while True:
            if not self.queue:
                if self.state == "idle":      # no job: keep driving round the lane
                    nxt = (fm.LANE_INDEX[self.last_node] + 1) % len(fm.LANE)
                    self.queue = [fm.LANE[nxt][0]]
                    continue
                self._arrived(now)            # reached the end of the plan
                if self.state in ("loading", "unloading", "charging"):
                    return 0.0, 0.0
                continue
            name = self.queue[0]
            tx, ty = fm.POINTS[name]
            stopping = self.state != "idle" and (len(self.queue) == 1 or name == "DOCK-HOLD")
            reach = fm.STOP_REACH_M if stopping else fm.PASS_REACH_M
            if math.hypot(tx - x, ty - y) >= reach:
                return drive_to(x, y, yaw, tx, ty, range_m, stopping=stopping)
            if name == "DOCK-HOLD" and not merge_clear(others):
                return 0.0, 0.0               # lane traffic has right of way
            self.queue.pop(0)
            self.last_node = name

    def _arrived(self, now):
        if self.state == "to_pickup":
            self.state, self.dwell_until = "loading", now + DWELL_S
        elif self.state == "to_dropoff":
            self.state, self.dwell_until = "unloading", now + DWELL_S
        elif self.state == "to_charger":
            self.state = "charging"
        elif self.state == "leaving_dock":
            self.state = "idle"               # charge job done

    def _finish_dwell(self):
        if self.state == "loading":
            self.carrying = True
            self.state = "to_dropoff"
            self.queue = [] if self.dropoff == self.pickup else fm.lane_path(self.pickup, self.dropoff)
        else:                                 # unloading done: delivery job done
            self.carrying = False
            self.state = "idle"


def merge_clear(others):
    """True when the lane at DOCK-OUT is clear, so a charged robot may rejoin it.

    Only lane traffic counts: robots coming towards DOCK-OUT (up to MERGE_CLEAR_M behind
    it) or still right at it. Robots that have already gone past do not matter.
    """
    mx, my = fm.POINTS["DOCK-OUT"]
    return not any(abs(oy - my) < 0.5 and mx - fm.MERGE_CLEAR_M < ox < mx + 0.6
                   for ox, oy in others)
