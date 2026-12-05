"""Where things are in the factory, and which way robots may drive. No ROS, no MuJoCo.

The AMR lane is one-way, counter-clockwise seen from above. Stations sit on the lane:
a robot stops at one to load or unload, and robots behind it queue. The charging dock is
a one-way spur off the south-west corner: in at the top, three pads in a row, out at the
bottom-right, back onto the lane at DOCK-OUT.
"""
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
