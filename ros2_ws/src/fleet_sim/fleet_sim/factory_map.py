"""Where things are in the factory, and which way robots may drive. No ROS, no MuJoCo.

The AMR lane is one-way, counter-clockwise seen from above. Stations sit on the lane:
a robot stops at one to load or unload, and robots behind it queue. A robot that has broken
down on the lane is passed on the inside (see KEEP_OUT). The charging dock is
a one-way spur off the south-west corner: in at the top, three pads in a row, out at the
bottom-right, back onto the lane at DOCK-OUT.
"""
import itertools
import math

# The lane, in driving order (it loops back from the last node to the first).
LANE = [
    ("SW", (-6.2, -2.2)),
    ("DOCK-OUT", (-4.8, -2.2)),     # where charged robots rejoin the lane
    ("PACK-1", (-3.5, -2.2)),       # packing benches along the south wall
    ("PACK-2", (0.0, -2.2)),
    ("PACK-3", (3.5, -2.2)),
    ("SHIP", (5.0, -2.2)),          # outgoing pallets, south-east corner
    ("SE", (6.2, -2.2)),
    ("CNC-2", (6.2, 0.0)),          # east machine cell
    ("NE", (6.2, 2.2)),
    ("RACK-A", (5.0, 2.2)),         # storage racks along the north wall
    ("RACK-B", (2.0, 2.2)),
    ("RACK-C", (-2.0, 2.2)),
    ("RACK-D", (-5.0, 2.2)),
    ("NW", (-6.2, 2.2)),
    ("CNC-1", (-6.2, 0.0)),         # west machine cell
]
LANE_INDEX = {name: i for i, (name, _) in enumerate(LANE)}
POINTS = dict(LANE)

STATIONS = {name for name, _ in LANE if "-" in name and not name.startswith("DOCK")}

# Charging dock: straight down from SW past PAD-1 and PAD-2, then east past PAD-3.
DOCK_PATH = [
    ("PAD-1", (-6.2, -3.1)),
    ("PAD-2", (-6.2, -4.0)),
    ("DOCK-SW", (-6.2, -4.6)),
    ("PAD-3", (-5.3, -4.6)),
    ("DOCK-SE", (-4.8, -4.6)),
    ("DOCK-HOLD", (-4.8, -3.2)),    # wait here until the lane at DOCK-OUT is clear
    ("DOCK-OUT", (-4.8, -2.2)),
]
PADS = ["PAD-3", "PAD-2", "PAD-1"]  # fill the deepest pad first: nobody has to pass a busy pad
POINTS.update(DOCK_PATH)

# Before driving past DOCK-HOLD, the lane must be clear this far before DOCK-OUT.
MERGE_CLEAR_M = 1.4

# How close counts as "arrived": stations and pads are exact stops, lane corners are not.
STOP_REACH_M = 0.15
PASS_REACH_M = 0.35


def lane_path(after, to):
    """Lane nodes from the one after `after` up to and including `to`, driving forward."""
    i, path = LANE_INDEX[after], []
    while True:
        i = (i + 1) % len(LANE)
        path.append(LANE[i][0])
        if LANE[i][0] == to:
            return path


def dock_in_path(after, pad):
    """From lane node `after` round to SW, then down the dock to `pad`."""
    path = [] if after == "SW" else lane_path(after, "SW")
    for name, _ in DOCK_PATH:
        path.append(name)
        if name == pad:
            return path
    raise ValueError(f"unknown pad {pad}")


def dock_out_path(pad):
    """From `pad` out through the rest of the dock to DOCK-OUT on the lane."""
    names = [name for name, _ in DOCK_PATH]
    return names[names.index(pad) + 1:]


def lane_distance(after, to):
    """Metres driven from lane node `after` to `to`, going forward (0 if the same)."""
    if after == to:
        return 0.0
    total, prev = 0.0, POINTS[after]
    for name in lane_path(after, to):
        total += math.dist(prev, POINTS[name])
        prev = POINTS[name]
    return total


def free_pad(busy):
    """The pad to send a robot to, given the pads already taken, or None if the dock is full.

    The dock is one lane, so a robot can only reach a pad if no busy pad is in the way:
    take the deepest free pad that comes before the first busy one.
    """
    names = [name for name, _ in DOCK_PATH]
    reachable = []
    for name in names:
        if name in busy:
            break
        if name in PADS:
            reachable.append(name)
    return reachable[-1] if reachable else None


def lane_start(fraction):
    """A point `fraction` of the way round the lane, and the lane node just before it.

    Lets N robots start evenly spaced: robot i starts at lane_start(i / N).
    Returns (x, y, yaw, previous_node).
    """
    n = len(LANE)
    seg = [math.dist(LANE[k][1], LANE[(k + 1) % n][1]) for k in range(n)]
    s = (fraction % 1.0) * sum(seg)
    k = 0
    while s >= seg[k]:
        s -= seg[k]
        k += 1
    (ax, ay), (bx, by) = LANE[k][1], LANE[(k + 1) % n][1]
    t = s / seg[k]
    return ax + t * (bx - ax), ay + t * (by - ay), math.atan2(by - ay, bx - ax), LANE[k][0]


# ---- passing a broken-down robot ----------------------------------------------------------
# Solid things a robot must not drive into when it leaves the lane to pass a stopped robot:
# (x_min, x_max, y_min, y_max). The lane's inside edge is open floor except for these.
KEEP_OUT = [
    (-5.10, -4.40, -0.60, 0.60),    # CNC-1 machine
    (4.40, 5.10, -0.60, 0.60),      # CNC-2 machine
    (-4.00, 4.00, -0.41, 0.41),     # conveyor
    (-6.95, -6.75, -4.60, -2.60),   # charging dock frame
]
HALL = (-7.0, 7.0, -5.0, 5.0)       # inside faces of the walls
CLEARANCE_M = 0.3                   # robot half-width plus a margin


def floor_clear(x, y, margin=CLEARANCE_M):
    """True if a robot centred at (x, y) touches no machine, conveyor or wall."""
    x0, x1, y0, y1 = HALL
    if not (x0 + margin < x < x1 - margin and y0 + margin < y < y1 - margin):
        return False
    return not any(a - margin < x < b + margin and c - margin < y < d + margin
                   for a, b, c, d in KEEP_OUT)


def path_clear(points, step_m=0.05):
    """True if driving straight from point to point never touches anything solid."""
    for (ax, ay), (bx, by) in itertools.pairwise(points):
        n = max(1, int(math.dist((ax, ay), (bx, by)) / step_m))
        if not all(floor_clear(ax + (bx - ax) * k / n, ay + (by - ay) * k / n)
                   for k in range(n + 1)):
            return False
    return True


def near_lane(x, y, within_m=0.4):
    """True if (x, y) is on the lane (not in the dock or out on the floor)."""
    n = len(LANE)
    for k in range(n):
        (ax, ay), (bx, by) = LANE[k][1], LANE[(k + 1) % n][1]
        length2 = (bx - ax) ** 2 + (by - ay) ** 2
        t = max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / length2))
        if math.dist((x, y), (ax + t * (bx - ax), ay + t * (by - ay))) < within_m:
            return True
    return False


# ---- zones: where on the floor something happened -----------------------------------------
# A zone is a named place for grouping events ("faults by zone"): a station or pad if the robot
# is at one, else the lane segment or dock it is on, else open floor.
# The zone functions and the Grafana floor map take the layout as data (see layout()), so a
# different warehouse layout can be passed in instead of this factory.
AT_STOP_M = 0.6       # this close to a station or pad counts as being at it
ON_PATH_M = 0.6       # this close to the lane or dock path counts as being on it
DOCK = "DOCK"
FLOOR = "FLOOR"
UNKNOWN = "UNKNOWN"   # no pose seen yet


def layout():
    """This factory as plain data: the closed lane loop, the dock polyline (from the lane node
    it leaves at), and the named stops (stations and pads), each as [(name, (x, y)), ...]."""
    return {
        "lane": list(LANE),
        "dock": [("SW", POINTS["SW"])] + list(DOCK_PATH),
        "stops": [(name, POINTS[name]) for name, _ in LANE if name in STATIONS]
                 + [(name, POINTS[name]) for name in reversed(PADS)],
    }


def _segment_distance(p, a, b):
    """Distance from point p to the segment a-b."""
    (x, y), (ax, ay), (bx, by) = p, a, b
    length2 = (bx - ax) ** 2 + (by - ay) ** 2
    if length2 == 0:
        return math.dist(p, a)
    t = max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / length2))
    return math.dist(p, (ax + t * (bx - ax), ay + t * (by - ay)))


def lane_segments(lane=None):
    """(name, start, end) for every segment of a closed lane, in driving order: "A → B"."""
    lane = LANE if lane is None else lane
    n = len(lane)
    return [(f"{lane[k][0]} → {lane[(k + 1) % n][0]}", lane[k][1], lane[(k + 1) % n][1])
            for k in range(n)]


def zone(x, y, plan=None):
    """The zone name for floor position (x, y) in metres, on `plan` (default: layout()).

    A stop (station or pad) within AT_STOP_M wins, nearest first; otherwise the nearest lane
    segment, or DOCK, if within ON_PATH_M; otherwise FLOOR.
    """
    plan = layout() if plan is None else plan
    p = (x, y)
    if plan["stops"]:
        d, name = min((math.dist(p, point), name) for name, point in plan["stops"])
        if d <= AT_STOP_M:
            return name
    d, name = min((_segment_distance(p, a, b), name) for name, a, b in lane_segments(plan["lane"]))
    dock_points = [point for _, point in plan["dock"]]
    dock = min((_segment_distance(p, a, b) for a, b in itertools.pairwise(dock_points)),
               default=math.inf)
    if min(d, dock) > ON_PATH_M:
        return FLOOR
    return DOCK if dock < d else name


def zones(plan=None):
    """Every name zone() can return on `plan`, plus UNKNOWN."""
    plan = layout() if plan is None else plan
    stops = [name for name, _ in plan["stops"]]
    return stops + [name for name, _, _ in lane_segments(plan["lane"])] + [DOCK, FLOOR, UNKNOWN]
