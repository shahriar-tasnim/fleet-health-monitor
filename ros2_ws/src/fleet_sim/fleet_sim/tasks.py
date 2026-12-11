"""One robot's job: where it is going, what it carries, and how to drive there. No ROS.

A job is either a delivery (drive to the pickup station, load, drive to the drop-off
station, unload) or a charge (drive into the dock, charge on a pad, drive out). With no
job the robot keeps driving round the loop, so it never blocks anyone. Routes are the
shortest drive on the active layout's lane graph (factory_map.route); in a two-way aisle
the robot aims left of the centre line (factory_map.target_point) so oncoming robots pass.

A robot that has broken down on the lane (FAULTED or OFFLINE) is not waited for: the robot
behind it pulls out to the inside of the lane (or the outside, if a machine is in the way
on the inside), drives past, and rejoins the lane beyond it (factory_map.path_clear). In a
two-way aisle there is no room to pass: a robot turns back and leaves by the other end. A pass never carries
a robot beyond the next node it must reach; if one ever does, it drives on round the loop
instead of turning back against the lane.

Merge points are one robot at a time (fleet_sim.reservation) when the robot knows where the
others are (peers); without peers (single-robot tests) the older gap checks are used.
"""
import itertools
import math

from fleet_sim import factory_map as fm
from fleet_sim import reservation
from fleet_sim.route import ROBOT_RADIUS_M, drive_to, gap_ahead

DWELL_S = 3.0               # loading or unloading time at a station
CHARGE_FULL_PCT = 95.0      # leave the charger at this battery level
CHARGE_RATE_PCT_S = 4.0     # charging speed (fast, so the demo keeps moving)
PASS_SIDE_M = 0.7           # how far to the inside to pull out when passing a broken robot
PASS_LEAD_M = 0.6           # pull out this far before it, rejoin this far after it
PASS_LOOK_M = 1.7           # start passing when it is this close (centre to centre)
BLOCKED_STOP_M = 1.0        # a stop this close to a broken robot is served from behind it
PASS_CLEAR_M = 0.55         # a pass keeps our centre this far from the broken robot's
BEHIND_RAD = math.radians(100)   # a node further round than this from our heading is behind us
OVERSHOOT_LOOK_M = 2.0      # after a pass, a node this close and behind us was passed
ARRIVE_BEHIND_M = 0.6       # a stop passed by no more than this counts as reached
DRIVING = ("to_pickup", "to_dropoff", "to_charger", "leaving_dock")
BACKOFF_S = 1.5             # a nudged robot backs off this long, if there is room behind it
BACKOFF_SPEED = 3.0         # wheel speed backing off (rad/s)
BEHIND_CLEAR_M = 0.9        # room needed behind us (centre to centre) to back off


class TaskRunner:
    def __init__(self, start_fraction=0.0, robot_id="r1"):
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
        self.after_pass = False     # just finished a pass: check we did not drive by our stop
        self.claim = reservation.Claim(robot_id)
        self.waiting_for = ""       # the robot we are waiting for at a merge point, if any
        self.backoff_until = -1.0   # nudged: back off until then (sim time)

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

    def remaining_m(self, x, y):
        """Drive left to the destination in metres (passes included), or -1 with nowhere to go.

        Sent in the heartbeat: the monitor's NO_PROGRESS detector watches it shrink.
        """
        if self.state not in DRIVING or not self.queue:
            return -1.0
        points = [(x, y)] + list(self.detour)
        points.append(fm.target_point(self.last_node, self.queue[0]))
        points += [fm.POINTS[n] for n in self.queue[1:]]
        return sum(math.dist(a, b) for a, b in itertools.pairwise(points))

    def nudge(self, now):
        """The monitor says others are stuck behind us (JAM): try to get going again.

        Forget the pass we planned (look again), check we have not driven by our stop (drive
        on round the loop if we have), give up our merge claim (claim again behind those
        waiting now), and back off a little if there is room behind us.
        """
        self.detour = []
        self.after_pass = True
        self.cleared = None
        self.claim.release()
        self.backoff_until = now + BACKOFF_S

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
    def command(self, x, y, yaw, range_m, now, battery_pct, others=(), broken=(),
                peers=None, claims=None, broken_ids=(), wall=None, named=None):
        """Wheel speeds (left, right).

        others: [(x, y), ...] of the other robots; broken: those of them that are FAULTED
        or OFFLINE, so standing still, which we drive around instead of waiting behind.
        peers, claims, broken_ids, wall: for merge zones (see fleet_sim.reservation): where
        each other robot is {id: (x, y)}, the zones they claim {id: (zone, since)}, the ids
        of the broken ones, and the shared clock. peers=None: no zones.
        named: without zones, where each other robot is {id: (x, y)}, so that a robot waiting
        for loop traffic to pass can say which robot it waits for (waiting_for).
        """
        self.waiting_for = ""
        nearby = peers if peers is not None else named
        if now < self.backoff_until and nearby is not None and self.state not in (
                "loading", "unloading", "charging"):
            if self._room_behind(x, y, yaw, nearby, broken_ids):
                return -BACKOFF_SPEED, -BACKOFF_SPEED
            self.backoff_until = -1.0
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
            if not self.detour:
                self._turn_back(x, y, yaw, broken)
        while self.detour:
            tx, ty = self.detour[0]
            if math.hypot(tx - x, ty - y) >= fm.PASS_REACH_M:
                return drive_to(x, y, yaw, tx, ty, range_m)
            self.detour.pop(0)
            self.after_pass = not self.detour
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
            if self.after_pass and self._passed(x, y, yaw, name, now):
                continue
            zones = peers is not None
            if zones:
                self.claim.update(x, y, self.queue, wall if wall is not None else now)
            hold = fm.exit_hold(self.last_node, name) if self.cleared != name else None
            if hold is not None:                  # leaving an aisle: wait for our turn
                wait = self._exit_wait(x, y, yaw, range_m, hold, name, others, broken,
                                       peers, claims, broken_ids, named)
                if wait is not None:
                    return wait
            elif zones and self.claim.must_wait(x, y, peers, claims or {}, broken_ids):
                self.waiting_for = self.claim.waiting_for
                return 0.0, 0.0                   # a merge point ahead is someone else's turn
            tx, ty = fm.target_point(self.last_node, name)
            stopping = self.state != "idle" and (len(self.queue) == 1 or name == fm.DOCK_HOLD)
            reach = fm.STOP_REACH_M if stopping else fm.PASS_REACH_M
            if stopping and any(math.dist((tx, ty), b) < BLOCKED_STOP_M
                                and math.dist((x, y), b) < BLOCKED_STOP_M for b in broken):
                reach = 99.0                      # station taken by a broken robot: serve it from here
            if math.hypot(tx - x, ty - y) >= reach:
                return drive_to(x, y, yaw, tx, ty, range_m, stopping=stopping)
            if name == fm.DOCK_HOLD:
                if zones:                     # the dock exit is a merge zone: wait our turn
                    blocker = self._zone_blocker(fm.DOCK_EXIT, peers, claims, broken_ids)
                    if blocker:
                        self.waiting_for = blocker
                        return 0.0, 0.0
                elif named is not None:
                    blocker = fm.merge_blocker(_moving(named, broken_ids))
                    if blocker is not None:   # lane traffic has right of way
                        self.waiting_for = blocker
                        return 0.0, 0.0
                elif not merge_clear([o for o in others if o not in broken]):
                    return 0.0, 0.0           # lane traffic has right of way (a broken robot
                                              # is not traffic: we pass it like anyone else)
            self.queue.pop(0)
            self.came_from, self.last_node = self.last_node, name
            self.cleared = None
            self.after_pass = False

    def _passed(self, x, y, yaw, name, now):
        """After a pass: did we drive by `name`? Never turn back for it against the lane.

        A lane node we passed is skipped. A stop we passed is reached if it is only just
        behind us; otherwise we drive on round the loop and come to it again. Returns True
        if the plan changed (look at the queue again), False to drive on as planned.
        """
        tx, ty = fm.target_point(self.last_node, name)
        dist = math.hypot(tx - x, ty - y)
        error = math.atan2(ty - y, tx - x) - yaw
        error = abs(math.atan2(math.sin(error), math.cos(error)))
        if error < BEHIND_RAD or dist > OVERSHOOT_LOOK_M:
            self.after_pass = False               # it is ahead of us: all as planned
            return False
        stop = self.state != "idle" and len(self.queue) == 1
        self.queue.pop(0)
        if not stop or dist <= ARRIVE_BEHIND_M or name not in fm.LANE_INDEX:
            self.came_from, self.last_node = self.last_node, name   # passed it, or close enough
            return True
        nxt = fm.LANE[(fm.LANE_INDEX[name] + 1) % len(fm.LANE)][0]
        self.came_from, self.last_node = self.last_node, name
        self.queue = [nxt] + fm.lane_path(nxt, name, name)          # once more round the loop
        return True

    def _exit_wait(self, x, y, yaw, range_m, hold, name, others, broken,
                   peers=None, claims=None, broken_ids=(), named=None):
        """Drive to the hold point before an aisle exit and wait there until it is our turn
        (the exit is a merge zone), or without zones until the loop is clear.

        Returns wheel speeds while driving there or waiting, or None once we may go on.
        """
        px, py = fm.POINTS[self.last_node]
        nx, ny = fm.POINTS[name]
        d = math.dist((px, py), (nx, ny))
        along = ((x - hold[0]) * (nx - px) + (y - hold[1]) * (ny - py)) / d
        if along < -fm.PASS_REACH_M:
            return drive_to(x, y, yaw, *hold, range_m, stopping=True)
        if peers is not None:
            blocker = self._zone_blocker(name, peers, claims, broken_ids)
            if not blocker:
                self.cleared = name
                return None
            self.waiting_for = blocker
        elif named is not None:
            blocker = fm.junction_blocker(name, _moving(named, broken_ids))
            if blocker is None:
                self.cleared = name
                return None
            self.waiting_for = blocker
        elif fm.junction_clear(name, [o for o in others if o not in broken]):
            self.cleared = name
            return None
        return (0.0, 0.0) if along < 0.3 else None    # already out in the junction: go on

    def _zone_blocker(self, zone, peers, claims, broken_ids):
        """Who keeps us out of merge zone `zone` ("" if it is our turn)."""
        if self.claim.zone != zone:
            return ""                             # not ours to claim (too far): no zone rule
        return reservation.holder(zone, self.claim.zones[zone], peers, claims or {},
                                  broken_ids, self.claim.robot_id, self.claim.since)

    def _room_behind(self, x, y, yaw, peers, broken_ids):
        """True if nothing (robot or wall) is close behind us, so we may back off."""
        bx, by = x - BEHIND_CLEAR_M * math.cos(yaw), y - BEHIND_CLEAR_M * math.sin(yaw)
        if not fm.floor_clear(bx, by, ROBOT_RADIUS_M):
            return False
        return gap_ahead(x, y, yaw + math.pi, list(peers.values()), look_m=BEHIND_CLEAR_M) < 0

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
        if skipped and fm.two_way(skipped[-1], rest[0]) and skipped[-1] in fm.LANE_INDEX:
            # We were to turn into an aisle right beside the broken robot: there is no room to
            # get round it and turn in. Drive on along the loop instead, and come into that
            # aisle (or wherever we are going) from the other side.
            corner = skipped[-1]
            nxt = fm.LANE[(fm.LANE_INDEX[corner] + 1) % len(fm.LANE)][0]
            try:
                rest = [nxt] if stop is None else [nxt] + fm.route(nxt, stop, came_from=corner)
            except ValueError:
                return
            if stop is not None and rest[1:2] == [corner]:
                return                            # only way is back past it: wait
        nx, ny = fm.POINTS[rest[0]]
        if (nx - bx) * dx + (ny - by) * dy < 0 and math.dist((x, y), (nx, ny)) < dist:
            return                                # it comes before the broken robot: go there first
        d2 = math.dist((nx, ny), (bx, by))
        ex, ey = ((nx - bx) / d2, (ny - by) / d2) if d2 > 0.05 else (dx, dy)
        # The lane runs counter-clockwise, so the inside is on our left. Pass there; if a
        # machine or rack is in the way, pass on the outside (the loop is one-way, so there
        # is no oncoming traffic there either).
        for side in (PASS_SIDE_M, -PASS_SIDE_M):
            pull_out = (bx - PASS_LEAD_M * dx - side * dy, by - PASS_LEAD_M * dy + side * dx)
            rejoin = (bx + PASS_LEAD_M * ex - side * ey, by + PASS_LEAD_M * ey + side * ex)
            path = [(x, y), pull_out, rejoin, (nx, ny)]
            if fm.path_clear(path) and all(
                    _segment_distance((bx, by), p, q) >= PASS_CLEAR_M
                    for p, q in itertools.pairwise(path[1:])):
                break
        else:
            return                                # no room either side: wait
        for name in skipped:
            self.came_from, self.last_node = self.last_node, name
        self.queue = rest[:1] if self.state == "idle" else rest
        self.detour = [pull_out, rejoin]

    def _turn_back(self, x, y, yaw, broken):
        """In a two-way aisle with a broken robot in the way: turn round and leave the aisle
        by its other end (there is no room to pass in an aisle). Not if our stop is at it."""
        if fm.near_lane(x, y) or not self.queue:
            return
        ahead = self.queue[0]
        if not fm.two_way(self.last_node, ahead):
            return
        if not any(math.dist((x, y), b) < PASS_LOOK_M and self._in_path(x, y, b) for b in broken):
            return
        stop = self.queue[-1] if self.state != "idle" else None
        if stop is not None and any(math.dist(fm.POINTS[stop], b) < BLOCKED_STOP_M
                                    for b in broken):
            return                                # we are here for that station: wait
        back = self.last_node
        try:
            rest = (fm.route(back, stop, came_from=ahead) if stop is not None
                    else fm.roam_path(back, came_from=ahead))
        except ValueError:
            return
        if rest and rest[0] == ahead:
            return                                # no other way round: wait for an operator
        self.last_node, self.came_from = ahead, None     # as if we came from there
        self.queue = [back] + rest
        self.claim.release()
        self.cleared = None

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


def _moving(named, broken_ids):
    """The robots that are traffic: all but the broken ones (those we pass instead)."""
    return {rid: xy for rid, xy in named.items() if rid not in broken_ids}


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
