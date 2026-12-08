"""Merge points are one robot at a time: zone reservation. No ROS, no MuJoCo.

Where lanes merge or cross (the dock exit, every aisle mouth, plus any `reserve:` nodes in
the layout file) two robots must never try to use the same gap. Each such node is a zone: a
circle of ZONE_RADIUS_M round it. A robot whose next nodes go through a zone claims it when it
is CLAIM_M away and says so to the others (/fleet/zone_claims). It may enter the zone only
when nobody else is inside and nobody claimed it earlier (first come, first served; ties go
to the lower robot id). Otherwise it stops at the edge. It gives the zone up once it is out
the other side.

First come, first served replaces the old "loop traffic always goes first" rule at merges,
so a robot waiting at an aisle exit or the dock exit gets its turn instead of waiting for a
gap in the loop traffic (15-30 s in the Phase 2 runs).

Broken robots (FAULTED, OFFLINE) neither hold nor block a zone: the fleet drives round them.
Claims older than STALE_S without an update are dropped (the robot went quiet).
"""
import math

from fleet_sim import factory_map as fm

ZONE_RADIUS_M = 0.55    # zones of neighbouring nodes (1.2 m apart) must not overlap
CLAIM_M = 1.8           # claim a zone this far before its centre
EDGE_M = ZONE_RADIUS_M + 0.35   # wait for a zone with our centre this far from its centre
LEAVE_M = ZONE_RADIUS_M + 0.1   # out of the zone (with a little margin): give it up
LOOK_NODES = 2          # look this many nodes ahead of us for zones
STALE_S = 1.0


def zone_nodes(spec=None):
    """The nodes that are zones in a layout: the dock exit, both ends of every aisle, and the
    layout's own `reserve:` list. {name: (x, y)}."""
    spec = fm.SPEC if spec is None else spec
    names = [spec["dock"][-1]] + [n for a in spec.get("aisles") or [] for n in (a[0], a[-1])]
    names += list(spec.get("reserve") or [])
    pts = spec["nodes"]
    return {n: (float(pts[n][0]), float(pts[n][1])) for n in dict.fromkeys(names)}


def _order(rid):
    return (len(rid), rid)                       # r2 before r10


class Claim:
    """One robot's reservation state: the zone it claims, and since when (shared clock)."""

    def __init__(self, robot_id, zones=None):
        self.robot_id = robot_id
        self.zones = zone_nodes() if zones is None else zones
        self.zone = ""          # the zone we claim, "" for none
        self.since = 0.0
        self.waiting_for = ""   # robot we are waiting for at the edge of a zone, if any

    def update(self, x, y, upcoming, now):
        """Claim the next zone on our way (in the next LOOK_NODES nodes); with none ahead,
        keep the one we are still in until we are out of it. Inside a zone the others see us
        by position, so the claim only matters before we enter.

        upcoming: node names we are about to drive through, in order.
        """
        for name in list(upcoming)[:LOOK_NODES]:
            if name in self.zones and math.dist((x, y), self.zones[name]) < CLAIM_M:
                if name != self.zone:
                    self.zone, self.since = name, now
                return
        if self.zone and math.dist((x, y), self.zones[self.zone]) < LEAVE_M:
            return                                   # still in the one we just drove through
        self.zone = ""

    def release(self):
        """Claim again later with a fresh time (gives way to everyone waiting now)."""
        self.zone = ""

    def inside(self, x, y):
        return bool(self.zone) and math.dist((x, y), self.zones[self.zone]) < ZONE_RADIUS_M

    def must_wait(self, x, y, peers, claims, broken=()):
        """True if we have to stop at the edge of our zone now.

        peers: {robot_id: (x, y)} of the others; claims: {robot_id: (zone, since)} they sent;
        broken: robot ids that are FAULTED or OFFLINE. Sets waiting_for.
        """
        self.waiting_for = ""
        if not self.zone:
            return False
        centre = self.zones[self.zone]
        here = math.dist((x, y), centre)
        if here < ZONE_RADIUS_M or here > EDGE_M:
            return False                             # inside already, or not at the edge yet
        blocker = holder(self.zone, centre, peers, claims, broken, self.robot_id, self.since)
        if blocker:
            self.waiting_for = blocker
            return True
        return False


def holder(zone, centre, peers, claims, broken, me, since):
    """Who keeps robot `me` (claiming `zone` since `since`) out of the zone: a robot inside
    it, else the first robot that claimed it before us. "" if the zone is ours."""
    inside = [rid for rid, xy in peers.items()
              if rid != me and rid not in broken and math.dist(xy, centre) < ZONE_RADIUS_M]
    if inside:
        return min(inside, key=_order)
    earlier = [(s, _order(rid), rid) for rid, (z, s) in claims.items()
               if rid != me and z == zone and rid not in broken
               and (s, _order(rid)) < (since, _order(me))]
    return min(earlier)[2] if earlier else ""
