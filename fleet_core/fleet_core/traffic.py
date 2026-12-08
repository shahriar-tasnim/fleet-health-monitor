"""Traffic jams: which robot is holding up the others. No ROS imports, ever.

Every robot that is waiting says which robot it is waiting for (Heartbeat.blocked_by).
Following those links from robot to robot ends at the robot at the front of the queue: the
root. A jam is a root that has not moved for hold_s seconds with min_queue or more robots
waiting behind it (directly or down the queue), or a circle of robots each waiting for the
next (a deadlock: every robot in it is waiting for ever).
"""
from dataclasses import dataclass

from .models import HealthState
from .robot_health import RobotHealth

BROKEN = (HealthState.FAULTED, HealthState.OFFLINE)


@dataclass(frozen=True)
class Jam:
    root: str               # the robot at the front
    queued: tuple           # robots waiting behind it, nearest first where known
    deadlock: bool = False  # the robots wait for each other in a circle


def find_jams(robots: dict[str, RobotHealth], now: float, hold_s: float = 15.0,
              min_queue: int = 2) -> dict[str, Jam]:
    """Jams by root robot id. Broken roots (FAULTED, OFFLINE) are not jams: the fleet
    drives round them, and they have their own alerts."""
    waiting = {}
    for rid, h in robots.items():
        hb = h.last_heartbeat
        if (hb is not None and hb.blocked_by and hb.blocked_by != rid
                and h.state is not HealthState.OFFLINE and h.blocked_since is not None
                and now - h.blocked_since >= hold_s):
            waiting[rid] = hb.blocked_by
    queues: dict[str, list] = {}
    cycles: dict[str, bool] = {}
    for rid in sorted(waiting, key=_robot_order):
        chain, cur = [], rid
        while cur in waiting and cur not in chain:
            chain.append(cur)
            cur = waiting[cur]
        if cur in chain:                                  # a circle: deadlock
            ring = chain[chain.index(cur):]
            root = min(ring, key=_robot_order)
            cycles[root] = True
        else:
            root = cur
            h = robots.get(root)
            if h is None or h.state in BROKEN or not _stopped(h, now, hold_s):
                continue                                  # moving, gone, or broken: no jam
        queues.setdefault(root, [])
        if rid != root and rid not in queues[root]:
            queues[root].append(rid)
    return {root: Jam(root, tuple(q), cycles.get(root, False))
            for root, q in queues.items() if cycles.get(root) or len(q) >= min_queue}


def _stopped(h: RobotHealth, now: float, hold_s: float) -> bool:
    """Stood still for hold_s, and not just queued itself until a moment ago (the robot
    behind one that has just gone FAULTED is about to drive round it, not jammed)."""
    if h.moved_since is None or h.free_since is None:
        return False
    return now - max(h.moved_since, h.free_since) >= hold_s


def _robot_order(rid):
    return (len(rid), rid)                                # r2 before r10
