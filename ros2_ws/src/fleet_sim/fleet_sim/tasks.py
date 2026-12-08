"""One robot's job: where it is going, what it carries, and how to drive there. No ROS.

A job is either a delivery (drive to the pickup station, load, drive to the drop-off
station, unload) or a charge (drive into the dock, charge on a pad, drive out). With no
job the robot keeps driving round the loop, so it never blocks anyone. Routes are the
shortest drive on the active layout's lane graph (factory_map.route); in a two-way aisle
the robot aims left of the centre line (factory_map.target_point) so oncoming robots pass.

A robot that has broken down on the lane (FAULTED or OFFLINE) is not waited for: the robot
behind it pulls out to the inside of the lane, drives past, and rejoins the lane beyond it,
as long as nothing solid is in the way there (factory_map.path_clear).
"""
import itertools
import math

from fleet_sim import factory_map as fm
from fleet_sim.route import drive_to, gap_ahead

DWELL_S = 3.0               # loading or unloading time at a station
CHARGE_FULL_PCT = 95.0      # leave the charger at this battery level
CHARGE_RATE_PCT_S = 4.0     # charging speed (fast, so the demo keeps moving)
PASS_SIDE_M = 0.7           # how far to the inside to pull out when passing a broken robot
PASS_LEAD_M = 0.6           # pull out this far before it, rejoin this far after it
PASS_LOOK_M = 1.7           # start passing when it is this close (centre to centre)
BLOCKED_STOP_M = 1.0        # a stop this close to a broken robot is served from behind it


class TaskRunner:
    def __init__(self, start_fraction=0.0):
        x, y, yaw, previous = fm.lane_start(start_fraction)
        self.start_pose = (x, y, yaw)
        self.last_node = previous   # last node reached; new plans start after it
        self.came_from = None       # the node reached before last_node (no U-turns back to it)
        self.cleared = None         # loop node we were let onto at an aisle exit
        self.queue = []             # node names still to drive to, in order
        self.state = "idle"         # idle, to_pickup, loading, to_dropoff, unloading,
                                    # to_charger, charging, leaving_dock
        self.task_id = self.kind = self.cargo = self.pickup = self.dropoff = ""
        self.carrying = False
        self.dwell_until = 0.0
        self.detour = []            # (x, y) points to drive through first, to pass a robot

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
                "leaving_dock": fm.DOCK_EXIT}.get(self.state, "")

    # ---- taking a job ---------------------------------------------------------------------
    def assign(self, task_id, kind, cargo, pickup, dropoff):
        """Start a job. Ignored (returns False) while busy, or if we already took this one."""
        if self.state != "idle" or task_id == self.task_id:
            return False
        self.task_id, self.kind, self.cargo = task_id, kind, cargo
        self.pickup, self.dropoff = pickup, dropoff
        target = dropoff if kind == "charge" else pickup
        start = self.plan_node
        came_from = self.last_node if self.queue else self.came_from
        keep = self.queue[:1]                 # finish driving to the node we are heading for
        if start == target:
            rest = []
        elif kind == "charge":
            rest = fm.dock_in_path(start, target, came_from)
        else:
            rest = fm.lane_path(start, target, came_from)
        self.queue = keep + rest
        self.state = "to_charger" if kind == "charge" else "to_pickup"
        return True

    def cancel(self, task_id):
        """Drop a delivery: the dispatcher gave it to someone else (we broke down, or are late).

        If we were carrying the part, it is taken off us and a fresh one is picked up by
        the robot that gets the order.
        """
        if task_id != self.task_id or self.state not in (
                "to_pickup", "loading", "to_dropoff", "unloading"):
            return False
        self.state, self.carrying = "idle", False
        self.queue = self.queue[:1]               # finish the stretch we are on, then roam
        return True

    # ---- driving --------------------------------------------------------------------------
    def command(self, x, y, yaw, range_m, now, battery_pct, others=(), broken=()):
        """Wheel speeds (left, right).

        others: [(x, y), ...] of the other robots; broken: those of them that are FAULTED
        or OFFLINE, so standing still, which we drive around instead of waiting behind.
        """
        if self.state in ("loading", "unloading"):
            if now < self.dwell_until:
                return 0.0, 0.0
            self._finish_dwell()
        if self.state == "charging":
            if battery_pct < CHARGE_FULL_PCT:
                return 0.0, 0.0
            self.state = "leaving_dock"
            self.queue = fm.dock_out_path(self.last_node)
        if broken and not self.detour:
            self._plan_detour(x, y, yaw, broken)
        while self.detour:
            tx, ty = self.detour[0]
            if math.hypot(tx - x, ty - y) >= fm.PASS_REACH_M:
                return drive_to(x, y, yaw, tx, ty, range_m)
            self.detour.pop(0)
        while True:
            if not self.queue:
                if self.state == "idle":      # no job: keep driving round the loop
                    self.queue = fm.roam_path(self.last_node, self.came_from)
                    continue
                self._arrived(now)            # reached the end of the plan
                if self.state in ("loading", "unloading", "charging"):
                    return 0.0, 0.0
                continue
            name = self.queue[0]
            hold = fm.exit_hold(self.last_node, name) if self.cleared != name else None
            if hold is not None:                  # leaving an aisle: loop traffic goes first
                wait = self._exit_wait(x, y, yaw, range_m, hold, name, others, broken)
                if wait is not None:
                    return wait
            tx, ty = fm.target_point(self.last_node, name)
            stopping = self.state != "idle" and (len(self.queue) == 1 or name == fm.DOCK_HOLD)
            reach = fm.STOP_REACH_M if stopping else fm.PASS_REACH_M
            if stopping and any(math.dist((tx, ty), b) < BLOCKED_STOP_M
                                and math.dist((x, y), b) < BLOCKED_STOP_M for b in broken):
                reach = 99.0                      # station taken by a broken robot: serve it from here
            if math.hypot(tx - x, ty - y) >= reach:
                return drive_to(x, y, yaw, tx, ty, range_m, stopping=stopping)
            if name == fm.DOCK_HOLD and not merge_clear([o for o in others if o not in broken]):
                return 0.0, 0.0               # lane traffic has right of way (a broken robot
                                              # is not traffic: we pass it like anyone else)
            self.queue.pop(0)
            self.came_from, self.last_node = self.last_node, name
            self.cleared = None

    def _exit_wait(self, x, y, yaw, range_m, hold, name, others, broken):
        """Drive to the hold point before an aisle exit and wait there until the loop is clear.

        Returns wheel speeds while driving there or waiting, or None once we may go on.
        """
        px, py = fm.POINTS[self.last_node]
        nx, ny = fm.POINTS[name]
        d = math.dist((px, py), (nx, ny))
        along = ((x - hold[0]) * (nx - px) + (y - hold[1]) * (ny - py)) / d
        if along < -fm.PASS_REACH_M:
            return drive_to(x, y, yaw, *hold, range_m, stopping=True)
        if fm.junction_clear(name, [o for o in others if o not in broken]):
            self.cleared = name
            return None
        return (0.0, 0.0) if along < 0.3 else None    # already out in the junction: go on

    def _plan_detour(self, x, y, yaw, broken):
        """If a broken robot stands in the lane ahead, plan a way round it on the inside."""
        if not fm.near_lane(x, y):
            return                                # in the dock: nowhere to pass
        ahead = [b for b in broken if fm.near_lane(*b) and 0.0 < math.dist((x, y), b) < PASS_LOOK_M
                 and (self._in_path(x, y, b) or gap_ahead(x, y, yaw, [b]) > 0)]
        if not ahead:
            return
        bx, by = min(ahead, key=lambda b: math.dist((x, y), b))
        dist = math.dist((x, y), (bx, by))
        dx, dy = (bx - x) / dist, (by - y) / dist
        stop = self.queue[-1] if self.state != "idle" and self.queue else None
        if stop is not None and math.dist(fm.POINTS[stop], (bx, by)) < BLOCKED_STOP_M:
            return                                # our stop is right there: wait behind it
        # Lane nodes between us and just past the broken robot are skipped. With no job we
        # only know the next node, so look a few lane nodes further.
        nodes = list(self.queue)
        if self.state == "idle":
            last = nodes[-1] if nodes else self.last_node
            if last not in fm.LANE_INDEX:
                return
            k = fm.LANE_INDEX[last]
            nodes += [fm.LANE[(k + j) % len(fm.LANE)][0] for j in range(1, 4)]
        skipped = []
        for name in nodes:
            px, py = fm.POINTS[name]
            if name == stop or (px - bx) * dx + (py - by) * dy > PASS_LEAD_M + 0.3 \
                    or math.dist((px, py), (bx, by)) > dist + 0.3:
                break
            skipped.append(name)
        rest = nodes[len(skipped):]
        if not rest:
            return
        nx, ny = fm.POINTS[rest[0]]
        d2 = math.dist((nx, ny), (bx, by))
        ex, ey = ((nx - bx) / d2, (ny - by) / d2) if d2 > 0.05 else (dx, dy)
        # The lane runs counter-clockwise, so the inside is on our left.
        pull_out = (bx - PASS_LEAD_M * dx - PASS_SIDE_M * dy, by - PASS_LEAD_M * dy + PASS_SIDE_M * dx)
        rejoin = (bx + PASS_LEAD_M * ex - PASS_SIDE_M * ey, by + PASS_LEAD_M * ey + PASS_SIDE_M * ex)
        if not fm.path_clear([(x, y), pull_out, rejoin, (nx, ny)]):
            return                                # a machine is in the way: wait
        for name in skipped:
            self.came_from, self.last_node = self.last_node, name
        self.queue = rest[:1] if self.state == "idle" else rest
        self.detour = [pull_out, rejoin]

    def _in_path(self, x, y, b, half_width=0.6):
        """b is on the way we are about to drive (the next couple of metres of our plan)."""
        points = [(x, y)] + [fm.POINTS[name] for name in self.queue[:3]]
        if self.state == "idle" and len(points) < 3:
            last = self.queue[-1] if self.queue else self.last_node
            if last in fm.LANE_INDEX:
                points.append(fm.LANE[(fm.LANE_INDEX[last] + 1) % len(fm.LANE)][1])
        return any(_segment_distance(b, p, q) < half_width for p, q in itertools.pairwise(points))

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
            self.queue = [] if self.dropoff == self.pickup else \
                fm.lane_path(self.pickup, self.dropoff, self.came_from)
        else:                                 # unloading done: delivery job done
            self.carrying = False
            self.state = "idle"


def merge_clear(others):
    """True when the loop at the dock exit is clear, so a charged robot may rejoin it."""
    return fm.merge_clear(others)


def _segment_distance(b, p, q):
    """Distance from point b to the segment p-q."""
    (px, py), (qx, qy) = p, q
    length2 = (qx - px) ** 2 + (qy - py) ** 2
    if length2 < 1e-12:
        return math.dist(b, p)
    s = max(0.0, min(1.0, ((b[0] - px) * (qx - px) + (b[1] - py) * (qy - py)) / length2))
    return math.dist(b, (px + s * (qx - px), py + s * (qy - py)))
