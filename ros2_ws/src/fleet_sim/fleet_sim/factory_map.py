"""Where things are in the warehouse, and which way robots may drive. No ROS, no MuJoCo.

The floor plan comes from a layout file (fleet_sim/layouts/<name>.yaml). Every layout has:

    loop      a one-way lane round the hall (counter-clockwise seen from above). Idle robots
              drive round it, and every station is reached from it.
    aisles    two-way paths between loop nodes (may be empty). Robots keep left in them,
              so two robots can pass.
    dock      a one-way charging spur from a loop node, past the pads, back onto the loop.
    stations  where robots stop to load and unload; pads, where they charge.
    flows     what the dispatcher orders (from pickups to drop-offs).

Robots route on that graph by the shortest drive (dock edges only to and from a pad).
A robot that has broken down on the loop is passed on the inside (see KEEP_OUT).

One layout is active per process: factory_loop unless use(name) picks another (each robot,
the dispatcher and the monitor call use() with their `layout` parameter). The module-level
names below (LANE, POINTS, STATIONS, PADS, ...) always describe the active layout.
"""
import heapq
import itertools
import math
import os
from pathlib import Path

import yaml

DEFAULT = "factory_loop"

# How close counts as "arrived": stations and pads are exact stops, lane corners are not.
STOP_REACH_M = 0.15
PASS_REACH_M = 0.35
# Before driving past the dock hold point, the loop must be clear this far before the merge.
MERGE_CLEAR_M = 1.4
# A robot leaving an aisle waits this far before the loop until the loop is clear (loop
# traffic has right of way; waiting further in keeps it out of the way of robots turning in).
EXIT_HOLD_M = 1.0
# In a two-way aisle robots drive this far left of the centre line. Left, because the loop
# runs counter-clockwise: turning into or out of an aisle is always a left turn, and keeping
# left means the robot turning in never crosses the one turning out.
KEEP_LEFT_M = 0.35
# Aisle edges cost this much more than their length, so through traffic keeps to the loop
# unless the aisle saves real distance.
AISLE_COST = 1.25


# ---- layout files ---------------------------------------------------------------------------
def layout_dir():
    """Where the layout files are: $FLEET_LAYOUT_DIR, the source tree, or the installed share."""
    candidates = []
    if os.environ.get("FLEET_LAYOUT_DIR"):
        candidates.append(Path(os.environ["FLEET_LAYOUT_DIR"]))
    candidates.append(Path(__file__).resolve().parents[1] / "layouts")
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory("fleet_sim")) / "layouts")
    except (ImportError, LookupError):     # no ROS, or the package is not installed
        pass
    for d in candidates:
        if d.is_dir():
            return d
    raise FileNotFoundError("no fleet_sim layouts directory found")


def available():
    """Names of the layouts that can be loaded, default first."""
    names = sorted(p.stem for p in layout_dir().glob("*.yaml"))
    return sorted(names, key=lambda n: n != DEFAULT)


class LayoutError(ValueError):
    pass


def load(name):
    """Read and check one layout. Returns the plain spec (dict); see validate()."""
    path = layout_dir() / f"{name}.yaml"
    if not path.is_file():
        raise LayoutError(f"unknown layout {name!r} (have: {', '.join(available())})")
    spec = yaml.safe_load(path.read_text())
    if spec.get("name") != name:
        raise LayoutError(f"{path.name}: name is {spec.get('name')!r}, expected {name!r}")
    problems = validate(spec)
    if problems:
        raise LayoutError(f"{path.name}: " + "; ".join(problems))
    return spec


def validate(spec):
    """Problems with a layout spec, as a list of sentences (empty if it is fine).

    Checks that every name used is a node, the loop and dock are well formed, and that every
    station and pad can be reached from every loop node and left again.
    """
    problems = []
    nodes = spec.get("nodes") or {}
    loop, dock = spec.get("loop") or [], spec.get("dock") or []
    for key in ("name", "title", "hall", "nodes", "loop", "dock", "pads", "stations", "flows"):
        if not spec.get(key):
            problems.append(f"missing {key}")
    if problems:
        return problems
    used = list(loop) + [n for a in spec.get("aisles") or [] for n in a] + list(dock) \
        + list(spec["pads"]) + list(spec["stations"]) + [spec.get("dock_hold") or loop[0]] \
        + [n for f in spec["flows"] for n in f["from"] + f["to"]]
    missing = sorted({n for n in used if n not in nodes})
    if missing:
        return [f"unknown nodes {missing}"]
    if len(set(loop)) != len(loop) or len(loop) < 3:
        problems.append("loop needs 3 or more distinct nodes")
    if dock[0] not in loop or dock[-1] not in loop:
        problems.append("dock must start and end on the loop")
    if any(p not in dock for p in spec["pads"]):
        problems.append("every pad must be on the dock")
    if spec.get("dock_hold") and spec["dock_hold"] not in dock:
        problems.append("dock_hold must be on the dock")
    for aisle in spec.get("aisles") or []:
        if aisle[0] not in loop or aisle[-1] not in loop:
            problems.append(f"aisle {aisle[0]}..{aisle[-1]} must start and end on the loop")
    for f in spec["flows"]:
        if f.get("weight", 1) <= 0:
            problems.append(f"flow {f['cargo']}: weight must be positive")
        for n in f["from"] + f["to"]:
            if n not in spec["stations"]:
                problems.append(f"flow {f['cargo']}: {n} is not a station")
    if problems:
        return problems
    graph = _graph(spec)
    dock_nodes = set(dock[1:-1])
    for target in list(spec["stations"]) + list(spec["pads"]):
        for start in loop:
            if _shortest(graph, start, target, dock_nodes) is None:
                problems.append(f"{target} cannot be reached from {start}")
                break
            if _shortest(graph, target, start, dock_nodes) is None:
                problems.append(f"cannot get from {target} back to {start}")
                break
    return problems


def _graph(spec):
    """{node: {next_node: metres}} for the loop, aisles (both ways) and dock."""
    pts = {k: tuple(v) for k, v in spec["nodes"].items()}
    g = {k: {} for k in pts}

    def add(a, b, cost=1.0):
        g[a][b] = cost * math.dist(pts[a], pts[b])

    loop = spec["loop"]
    for a, b in zip(loop, loop[1:] + loop[:1], strict=True):
        add(a, b)
    for aisle in spec.get("aisles") or []:
        for a, b in itertools.pairwise(aisle):
            add(a, b, AISLE_COST)
            add(b, a, AISLE_COST)
    for a, b in itertools.pairwise(spec["dock"]):
        add(a, b)
    return g


def _shortest(graph, start, goal, dock_nodes, came_from=None):
    """Shortest path start -> goal as [nodes after start ... goal], or None.

    Dock nodes are only driven through when the trip starts or ends in the dock, so the
    charging spur is never a shortcut. came_from: the node we just drove from; the path
    does not turn straight back to it (no U-turns in a two-way aisle, where the robot would
    cut across oncoming traffic).
    """
    if start == goal:
        return []
    allow_dock = start in dock_nodes or goal in dock_nodes
    dist, prev, heap = {start: 0.0}, {}, [(0.0, start)]
    while heap:
        d, node = heapq.heappop(heap)
        if node == goal:
            path = [goal]
            while prev[path[-1]] != start:
                path.append(prev[path[-1]])
            return path[::-1]
        if d > dist.get(node, math.inf):
            continue
        for nxt, w in graph[node].items():
            if nxt in dock_nodes and not allow_dock:
                continue
            if node == start and nxt == came_from:
                continue
            if d + w < dist.get(nxt, math.inf):
                dist[nxt], prev[nxt] = d + w, node
                heapq.heappush(heap, (d + w, nxt))
    return None


# ---- the active layout ----------------------------------------------------------------------
ACTIVE = None


def use(name=None):
    """Make `name` (default: $FLEET_LAYOUT or factory_loop) the active layout. Returns its spec."""
    global ACTIVE, SPEC, TITLE, SCENE, HALL, POINTS, LANE, LANE_INDEX, AISLES, TWO_WAY
    global DOCK_PATH, DOCK_ENTRY, DOCK_EXIT, DOCK_HOLD, DOCK_NODES, PADS, STATIONS
    global STATION_LIST, FLOWS, KEEP_OUT, GRAPH, SCENERY
    name = name or os.environ.get("FLEET_LAYOUT") or DEFAULT
    spec = load(name)
    ACTIVE, SPEC, TITLE = name, spec, spec["title"]
    SCENE = spec.get("scene")                      # hand-made scene, or None: generate one
    HALL = tuple(spec["hall"])
    POINTS = {k: (float(v[0]), float(v[1])) for k, v in spec["nodes"].items()}
    LANE = [(n, POINTS[n]) for n in spec["loop"]]
    LANE_INDEX = {n: i for i, (n, _) in enumerate(LANE)}
    AISLES = [list(a) for a in spec.get("aisles") or []]
    TWO_WAY = {frozenset(p) for a in AISLES for p in itertools.pairwise(a)}
    DOCK_ENTRY, DOCK_EXIT = spec["dock"][0], spec["dock"][-1]
    DOCK_PATH = [(n, POINTS[n]) for n in spec["dock"][1:]]     # after the entry, to the exit
    DOCK_NODES = set(spec["dock"][1:-1])
    DOCK_HOLD = spec.get("dock_hold")
    PADS = list(spec["pads"])
    STATION_LIST = list(spec["stations"])
    STATIONS = set(STATION_LIST)
    FLOWS = [(f["cargo"], list(f["from"]), list(f["to"]), f.get("weight", 1))
             for f in spec["flows"]]
    KEEP_OUT = [tuple(b) for b in spec.get("keep_out") or []]
    SCENERY = spec.get("scenery") or {}
    GRAPH = _graph(spec)
    return spec


use()


# ---- routing --------------------------------------------------------------------------------
def route(after, to, came_from=None):
    """Nodes to drive through from node `after` to `to` (excluding `after`), shortest drive.

    came_from: the node the robot reached `after` from; it will not turn straight back
    (unless there is no other way).
    """
    path = _shortest(GRAPH, after, to, DOCK_NODES, came_from)
    if path is None and came_from is not None:
        path = _shortest(GRAPH, after, to, DOCK_NODES)
    if path is None:
        raise ValueError(f"no way from {after} to {to} in layout {ACTIVE}")
    return path


def lane_path(after, to, came_from=None):
    """Nodes from the one after `after` up to and including `to` (the shortest route)."""
    return route(after, to, came_from)


def dock_in_path(after, pad, came_from=None):
    """From node `after` into the dock, to `pad`."""
    return route(after, pad, came_from)


def dock_out_path(pad):
    """From `pad` out through the rest of the dock to where it rejoins the loop."""
    return route(pad, DOCK_EXIT)


def lane_distance(after, to):
    """Cost of the shortest route from node `after` to `to`: metres, aisles weighted (0 if the same)."""
    total, prev = 0.0, after
    for name in route(after, to):
        total += GRAPH[prev][name]
        prev = name
    return total


def roam_path(node, came_from=None):
    """Where an idle robot drives next: the next loop node, or the shortest way onto the loop."""
    if node in LANE_INDEX:
        return [LANE[(LANE_INDEX[node] + 1) % len(LANE)][0]]
    paths = [route(node, n, came_from) for n, _ in LANE]
    return min(paths, key=lambda p: sum(GRAPH[a][b] for a, b in itertools.pairwise([node] + p)))


def two_way(a, b):
    return frozenset((a, b)) in TWO_WAY


def target_point(prev, name):
    """Where to aim for node `name` coming from node `prev`: the node itself, or in a two-way
    aisle a point KEEP_LEFT_M to the left of the centre line, so oncoming robots pass."""
    x, y = POINTS[name]
    if prev not in POINTS or not two_way(prev, name):
        return x, y
    px, py = POINTS[prev]
    d = math.dist((px, py), (x, y))
    dx, dy = (x - px) / d, (y - py) / d
    return x - KEEP_LEFT_M * dy, y + KEEP_LEFT_M * dx       # left of the direction of travel


def free_pad(busy):
    """The pad to send a robot to, given the pads already taken, or None if none can be reached.

    The dock is one lane, so a robot can only reach a pad if no busy pad is on the way:
    take the first pad (in fill order) whose route from the dock entry is free.
    """
    for pad in PADS:
        if pad not in busy and not any(n in busy for n in route(DOCK_ENTRY, pad)):
            return pad
    return None


def lane_start(fraction):
    """A point `fraction` of the way round the loop, and the loop node just before it.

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


def merge_clear(others):
    """True when the loop at the dock exit is clear, so a charged robot may rejoin it."""
    return junction_clear(DOCK_EXIT, others)


def merge_blocker(others):
    """Which loop robot keeps a charged robot from rejoining the loop (None if clear)."""
    return junction_blocker(DOCK_EXIT, others)


def exit_hold(prev, name):
    """Where a robot driving from aisle node `prev` out to loop node `name` waits for the loop
    to be clear: EXIT_HOLD_M before it, in its lane. None if that is not an aisle exit."""
    if name not in LANE_INDEX or prev not in POINTS or not two_way(prev, name):
        return None
    (px, py), (tx, ty) = POINTS[prev], target_point(prev, name)
    d = math.dist((px, py), POINTS[name])
    hold = min(EXIT_HOLD_M, d)
    return tx - hold * (POINTS[name][0] - px) / d, ty - hold * (POINTS[name][1] - py) / d


def junction_clear(name, others):
    """True when the loop at loop node `name` is clear, so a robot may join it there.

    Only loop traffic counts: robots coming towards the node (up to MERGE_CLEAR_M before it)
    or still right at it. Robots that have already gone past do not matter.
    """
    return junction_blocker(name, dict(enumerate(others))) is None


def junction_blocker(name, others):
    """Which loop robot keeps us from joining the loop at node `name` (None if it is clear).

    others: {id: (x, y)}. Same rule as junction_clear; if several robots are in the way, the
    one nearest the node is named (it is the one that has to go by first).
    """
    mx, my = POINTS[name]
    px, py = LANE[LANE_INDEX[name] - 1][1]          # the loop node before it
    d = math.dist((px, py), (mx, my))
    ux, uy = (mx - px) / d, (my - py) / d           # direction of loop traffic at the exit
    best, best_d = None, math.inf
    for rid, (ox, oy) in others.items():
        along = (ox - mx) * ux + (oy - my) * uy
        side = -(ox - mx) * uy + (oy - my) * ux
        if abs(side) < 0.5 and -MERGE_CLEAR_M < along < 0.6 and abs(along) < best_d:
            best, best_d = rid, abs(along)
    return best


# ---- passing a broken-down robot ------------------------------------------------------------
CLEARANCE_M = 0.3                   # robot half-width plus a margin


def floor_clear(x, y, margin=CLEARANCE_M):
    """True if a robot centred at (x, y) touches nothing in KEEP_OUT and no wall."""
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
    """True if (x, y) is on the loop (not in the dock, an aisle or out on the floor)."""
    n = len(LANE)
    return any(_segment_distance((x, y), LANE[k][1], LANE[(k + 1) % n][1]) < within_m
               for k in range(n))


# ---- zones: where on the floor something happened -----------------------------------------
# A zone is a named place for grouping events ("faults by zone"): a station or pad if the robot
# is at one, else the lane segment, aisle or dock it is on, else open floor.
# The zone functions and the Grafana floor map take the layout as data (see layout()).
AT_STOP_M = 0.6       # this close to a station or pad counts as being at it
ON_PATH_M = 0.6       # this close to the lane or dock path counts as being on it
DOCK = "DOCK"
FLOOR = "FLOOR"
UNKNOWN = "UNKNOWN"   # no pose seen yet


def layout(name=None):
    """A layout as plain data for zones and the floor map: the closed loop, the dock polyline
    (from the loop node it leaves at), the two-way aisles, and the named stops (stations,
    then pads), each as [(name, (x, y)), ...]. Default: the active layout."""
    spec = SPEC if name is None else load(name)
    pts = {k: (float(v[0]), float(v[1])) for k, v in spec["nodes"].items()}
    return {
        "lane": [(n, pts[n]) for n in spec["loop"]],
        "dock": [(n, pts[n]) for n in spec["dock"]],
        "aisles": [[(n, pts[n]) for n in a] for a in spec.get("aisles") or []],
        "stops": [(n, pts[n]) for n in spec["stations"]]
                 + [(n, pts[n]) for n in reversed(spec["pads"])],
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


def aisle_segments(aisles):
    """(name, start, end) for every two-way aisle segment: "A1-N ↔ A1-S"."""
    return [(f"{a[0]} ↔ {b[0]}", a[1], b[1]) for aisle in aisles
            for a, b in itertools.pairwise(aisle)]


def zone(x, y, plan=None):
    """The zone name for floor position (x, y) in metres, on `plan` (default: layout()).

    A stop (station or pad) within AT_STOP_M wins, nearest first; otherwise the nearest lane
    or aisle segment, or DOCK, if within ON_PATH_M; otherwise FLOOR.
    """
    plan = layout() if plan is None else plan
    p = (x, y)
    if plan["stops"]:
        d, name = min((math.dist(p, point), name) for name, point in plan["stops"])
        if d <= AT_STOP_M:
            return name
    segments = lane_segments(plan["lane"]) + aisle_segments(plan.get("aisles") or [])
    d, name = min((_segment_distance(p, a, b), name) for name, a, b in segments)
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
    segments = lane_segments(plan["lane"]) + aisle_segments(plan.get("aisles") or [])
    return stops + [name for name, _, _ in segments] + [DOCK, FLOOR, UNKNOWN]
