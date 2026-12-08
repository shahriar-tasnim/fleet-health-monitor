"""Drive a differential-drive robot along waypoints without hitting others. No ROS, no MuJoCo."""
import math

ROBOT_RADIUS_M = 0.23    # half the robot length: 44 cm square body plus bumpers
MIN_SPEED = 1.5           # below this wheel speed just wait: a crawl looks like a stall


class RouteFollower:
    def __init__(self, waypoints, reach_m=0.35, cruise=8.0, turn=4.0, slow_m=0.8, stop_m=0.35):
        if len(waypoints) < 2:
            raise ValueError("a route needs at least 2 waypoints")
        self.waypoints = list(waypoints)
        self.index = 1                      # robots start on waypoint 0, heading for 1
        self.reach_m, self.cruise, self.turn = reach_m, cruise, turn
        self.slow_m, self.stop_m = slow_m, stop_m

    @property
    def target(self):
        return self.waypoints[self.index]

    def command(self, x, y, yaw, range_m=-1.0):
        """Wheel speed targets (left, right) in rad/s for the robot at (x, y, yaw)."""
        tx, ty = self.target
        if math.hypot(tx - x, ty - y) < self.reach_m:          # reached: next waypoint, loop
            self.index = (self.index + 1) % len(self.waypoints)
            tx, ty = self.target
        return drive_to(x, y, yaw, tx, ty, range_m, self.cruise, self.turn,
                        self.slow_m, self.stop_m)


def drive_to(x, y, yaw, tx, ty, range_m=-1.0, cruise=8.0, turn=4.0, slow_m=0.8, stop_m=0.35,
             stopping=False):
    """Wheel speeds (left, right) to drive towards (tx, ty), waiting for anything close ahead.

    stopping: the target is where we stop, so ease off as we get near it.
    """
    error = math.atan2(ty - y, tx - x) - yaw
    error = math.atan2(math.sin(error), math.cos(error))      # wrap to [-pi, pi]
    if abs(error) > 0.6:                                       # far off heading: turn on the spot
        s = turn if error > 0 else -turn
        return -s, s
    if 0 < range_m < stop_m:                                   # something right ahead: wait
        return 0.0, 0.0
    speed = cruise
    if 0 < range_m < slow_m:                                   # something ahead: slow down
        speed *= (range_m - stop_m) / (slow_m - stop_m)
        if speed < MIN_SPEED:
            return 0.0, 0.0
    if stopping:                                               # ease in, but never crawl
        speed = min(speed, max(2 * MIN_SPEED, cruise * math.hypot(tx - x, ty - y) / 0.6))
    steer = 2.5 * error * cruise / 4                           # proportional steering
    return speed - steer, speed + steer


def yaw_from_quat(w, x, y, z):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def gap_ahead(x, y, yaw, others, half_width=0.55, look_m=2.0):
    """Free distance from our front to the nearest other robot in our path, or -1.

    "In our path" means ahead of us and within half_width of our centre line, so a
    robot beside us or behind us does not make us stop. others: [(x, y), ...].
    """
    c, s = math.cos(yaw), math.sin(yaw)
    best = -1.0
    for ox, oy in others:
        dx, dy = ox - x, oy - y
        ahead, side = dx * c + dy * s, -dx * s + dy * c
        if ahead <= 0 or abs(side) > half_width:
            continue
        gap = max(0.001, ahead - 2 * ROBOT_RADIUS_M)    # front-to-back clearance
        if gap < look_m and (best < 0 or gap < best):
            best = gap
    return best


def nearest_ahead(x, y, yaw, peers, half_width=0.55, look_m=2.0):
    """(robot_id, gap) of the nearest robot in our path (see gap_ahead), or ("", -1)."""
    best = ("", -1.0)
    for rid, xy in peers.items():
        gap = gap_ahead(x, y, yaw, [xy], half_width, look_m)
        if gap > 0 and (best[1] < 0 or gap < best[1]):
            best = (rid, gap)
    return best


def nearest(*ranges):
    """Smallest positive distance, or -1 if none (-1 means "nothing seen")."""
    seen = [r for r in ranges if r > 0]
    return min(seen) if seen else -1.0


def loop_from(loop, fraction):
    """The same closed loop, but starting at `fraction` (0..1) of the way round it.

    Lets N robots start evenly spaced: robot i gets loop_from(loop, i / N).
    """
    n = len(loop)
    seg = [math.dist(loop[k], loop[(k + 1) % n]) for k in range(n)]
    s = (fraction % 1.0) * sum(seg)
    k = 0
    while s >= seg[k]:
        s -= seg[k]
        k += 1
    (ax, ay), (bx, by) = loop[k], loop[(k + 1) % n]
    t = s / seg[k]
    if t < 1e-9:                                   # starts exactly on a waypoint
        return [loop[(k + j) % n] for j in range(n)]
    start = (round(ax + t * (bx - ax), 3), round(ay + t * (by - ay), 3))
    return [start] + [loop[(k + 1 + j) % n] for j in range(n)]
