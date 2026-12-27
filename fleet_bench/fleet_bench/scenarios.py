"""Incident catalogue and random injection schedules. No ROS imports, ever.

    python -m fleet_bench.scenarios --robots 10 --minutes 120 --seed 1 --out schedule.json

A schedule says when and to which robot each incident is injected; the bench_injector node
plays it against the running fleet and logs the times it actually applied, which is what the
labeller uses. Times are seconds from the start of the run.

S1 (congestion) comes from load, not injection: raise the order rate and the labeller finds
the queues from blocked_by. make_schedule skips it.

S2 drives one robot the wrong way until it meets another head-on; the deadlock is real (each
waits for the other) but it only forms if a robot comes the other way before the injection
ends, so the labeller records whether a ring formed. S3 is emulated: two neighbours are put
into a forward-and-back yield cycle, which reproduces a livelock's outside signature (motion
without progress, a queue behind) but not its cause.
"""
import argparse
import json
import os
import random
from dataclasses import asdict, dataclass

# Incident classes a monitor can be scored on. CONGESTION is benign: it should not page.
CONGESTION, DEADLOCK, LIVELOCK = "congestion", "deadlock", "livelock"
# SINGLE_STOP: one robot stands still and holds up the rest. A jammed motor and something
# dropped in front of the robot are one class, because the VDA 5050 state looks the same.
# SINGLE_FAULT: a fault inside one robot that shows directly (battery, reported error).
SINGLE_STOP, SINGLE_FAULT = "single_robot_stop", "single_fault"
ESTOP, COMMS_LOSS = "estop", "comms_loss"
LABELS = (CONGESTION, DEADLOCK, LIVELOCK, SINGLE_STOP, SINGLE_FAULT, ESTOP, COMMS_LOSS)
BENIGN = frozenset({CONGESTION})


@dataclass(frozen=True)
class Scenario:
    sid: str
    name: str
    label: str
    fault: str          # FaultInjector name (fleet_sim.faults.KNOWN), "" if not injected
    zone: bool          # True: several robots near one point at once
    ready: bool         # False: cannot be injected yet
    note: str
    pick: int = 0       # >0: this many neighbouring robots, chosen when it fires


CATALOGUE = {s.sid: s for s in (
    Scenario("S1", "Transient merge congestion", CONGESTION, "", False, False,
             "Raise the order rate; queues form and clear on their own."),
    Scenario("S2", "Head-on deadlock", DEADLOCK, "WRONG_WAY", False, True,
             "One robot drives against the lane until it meets another head-on."),
    Scenario("S3", "Livelock (emulated)", LIVELOCK, "YIELD_LOOP", False, True,
             "Two neighbours keep edging forward and backing off; no net progress.", pick=2),
    Scenario("S4", "Breakdown in an aisle", SINGLE_STOP, "MOTOR_STALL", False, True,
             "Wheels jam; the robots behind queue up."),
    Scenario("S5", "Single-robot E-stop", ESTOP, "ESTOP", False, True,
             "One E-stop; the robots behind queue up."),
    Scenario("S6", "Zone E-stop", ESTOP, "ESTOP", True, True,
             "Every robot near one point is E-stopped at the same moment."),
    Scenario("S7", "External obstruction", SINGLE_STOP, "OBSTACLE", False, True,
             "Something is dropped in front of a robot; nothing is broken."),
    Scenario("S8", "Telemetry dropout", COMMS_LOSS, "TELEMETRY_DROPOUT", False, True,
             "Status reports stop while the robot keeps driving; must not be called a jam."),
    Scenario("S9", "Battery drop", SINGLE_FAULT, "LOW_BATTERY", False, True,
             "Battery suddenly reads 15 %; tests that a detector does not claim a jam."),
)}


@dataclass(frozen=True)
class Injection:
    iid: str
    sid: str
    label: str
    fault: str
    robots: tuple       # empty for a zone scenario: the injector picks robots at run time
    t_on: float
    t_off: float
    zone_radius_m: float = 0.0
    pick: int = 0

    def to_dict(self):
        d = asdict(self)
        d["robots"] = list(self.robots)
        return d

    @classmethod
    def from_dict(cls, d):
        return cls(**{**d, "robots": tuple(d.get("robots") or ())})


def make_schedule(robot_ids, duration_s, seed, per_hour=6.0, hold_s=(30.0, 90.0),
                  warmup_s=120.0, cooldown_s=120.0, scenarios=None, zone_radius_m=2.5,
                  pick_radius_m=2.0):
    """Random injections over one run. Same arguments, same schedule.

    Start times are uniform over the run (after warmup, before cooldown), so a monitor cannot
    learn the timing. Incidents may overlap in time but never share a robot. Scenario types
    are drawn evenly from the ready ones.
    """
    rng = random.Random(seed)
    sids = [s for s in (scenarios or sorted(CATALOGUE)) if CATALOGUE[s].ready]
    if not sids:
        raise ValueError("no injectable scenarios selected")
    window = duration_s - warmup_s - cooldown_s - hold_s[1]
    if window <= 0:
        raise ValueError("run too short for warmup, cooldown and one incident")
    count = max(1, round(per_hour * duration_s / 3600.0))
    busy = {r: [] for r in robot_ids}          # robot -> [(t_on, t_off)]
    out = []
    for t_on in sorted(warmup_s + rng.random() * window for _ in range(count)):
        sc = CATALOGUE[sids[len(out) % len(sids)]] if len(out) < len(sids) \
            else CATALOGUE[rng.choice(sids)]
        t_off = t_on + rng.uniform(*hold_s)
        if sc.zone:
            robots, radius = (), zone_radius_m
        elif sc.pick:
            robots, radius = (), pick_radius_m
        else:
            free = [r for r in robot_ids
                    if all(t_off <= a or t_on >= b for a, b in busy[r])]
            if not free:
                continue
            robots, radius = (rng.choice(free),), 0.0
            busy[robots[0]].append((t_on, t_off))
        out.append(Injection(f"i{len(out) + 1:03d}", sc.sid, sc.label, sc.fault, robots,
                             round(t_on, 1), round(t_off, 1), radius, sc.pick))
    return out


def pick_zone(poses, centre_robot, radius_m, exclude=()):
    """Robots within radius_m of centre_robot (itself included), from {robot: (x, y)}."""
    if centre_robot not in poses:
        return ()
    cx, cy = poses[centre_robot]
    return tuple(sorted((r for r, (x, y) in poses.items()
                         if r not in exclude and (x - cx) ** 2 + (y - cy) ** 2 <= radius_m ** 2),
                        key=lambda r: (len(r), r)))


def pick_nearest(poses, centre_robot, count, radius_m, exclude=()):
    """centre_robot and its count-1 nearest free neighbours within radius_m, or () if there
    are not enough."""
    if centre_robot not in poses or centre_robot in exclude:
        return ()
    cx, cy = poses[centre_robot]
    near = sorted((((x - cx) ** 2 + (y - cy) ** 2, (len(r), r), r) for r, (x, y) in poses.items()
                   if r != centre_robot and r not in exclude
                   and (x - cx) ** 2 + (y - cy) ** 2 <= radius_m ** 2))
    if len(near) < count - 1:
        return ()
    return tuple(sorted([centre_robot] + [r for _, _, r in near[:count - 1]],
                        key=lambda r: (len(r), r)))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--robots", type=int, default=10)
    p.add_argument("--minutes", type=float, default=120.0)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--per-hour", type=float, default=6.0)
    p.add_argument("--scenarios", nargs="*", help="e.g. S4 S5 S7 (default: all ready ones)")
    p.add_argument("--out", required=True)
    a = p.parse_args(argv)
    ids = [f"r{i}" for i in range(1, a.robots + 1)]
    sched = make_schedule(ids, a.minutes * 60.0, a.seed, a.per_hour, scenarios=a.scenarios)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump({"robots": ids, "duration_s": a.minutes * 60.0, "seed": a.seed,
                   "injections": [i.to_dict() for i in sched]}, f, indent=1)
    print(f"{len(sched)} injections -> {a.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
