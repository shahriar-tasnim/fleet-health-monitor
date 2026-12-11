"""Incident catalogue and random injection schedules. No ROS imports, ever.

    python -m fleet_bench.scenarios --robots 10 --minutes 120 --seed 1 --out schedule.json

A schedule says when and to which robot each incident is injected; the bench_injector node
plays it against the running fleet and logs the times it actually applied, which is what the
labeller uses. Times are seconds from the start of the run.

Scenarios marked ready=False need simulator support that does not exist yet (S2 deadlock,
S3 livelock) or come from load rather than injection (S1 congestion: raise the order rate and
the labeller finds the queues from blocked_by). make_schedule skips them.
"""
import argparse
import json
import os
import random
from dataclasses import asdict, dataclass

# Incident classes a monitor can be scored on. CONGESTION is benign: it should not page.
CONGESTION, DEADLOCK, LIVELOCK = "congestion", "deadlock", "livelock"
SINGLE_FAULT, ESTOP, OBSTRUCTION, COMMS_LOSS = "single_fault", "estop", "obstruction", "comms_loss"
LABELS = (CONGESTION, DEADLOCK, LIVELOCK, SINGLE_FAULT, ESTOP, OBSTRUCTION, COMMS_LOSS)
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


CATALOGUE = {s.sid: s for s in (
    Scenario("S1", "Transient merge congestion", CONGESTION, "", False, False,
             "Raise the order rate; queues form and clear on their own."),
    Scenario("S2", "Deadlock at a merge", DEADLOCK, "", False, False,
             "Needs a switch to disable a merge lock or force a circular wait."),
    Scenario("S3", "Livelock", LIVELOCK, "", False, False,
             "Needs a symmetric-yield mode so two robots keep backing off."),
    Scenario("S4", "Breakdown in an aisle", SINGLE_FAULT, "MOTOR_STALL", False, True,
             "Wheels jam; the robots behind queue up."),
    Scenario("S5", "Single-robot E-stop", ESTOP, "ESTOP", False, True,
             "One E-stop; the robots behind queue up."),
    Scenario("S6", "Zone E-stop", ESTOP, "ESTOP", True, True,
             "Every robot near one point is E-stopped at the same moment."),
    Scenario("S7", "External obstruction", OBSTRUCTION, "OBSTACLE", False, True,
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

    def to_dict(self):
        d = asdict(self)
        d["robots"] = list(self.robots)
        return d

    @classmethod
    def from_dict(cls, d):
        return cls(**{**d, "robots": tuple(d.get("robots") or ())})


def make_schedule(robot_ids, duration_s, seed, per_hour=6.0, hold_s=(30.0, 90.0),
                  warmup_s=120.0, cooldown_s=120.0, scenarios=None, zone_radius_m=2.5):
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
        else:
            free = [r for r in robot_ids
                    if all(t_off <= a or t_on >= b for a, b in busy[r])]
            if not free:
                continue
            robots, radius = (rng.choice(free),), 0.0
            busy[robots[0]].append((t_on, t_off))
        out.append(Injection(f"i{len(out) + 1:03d}", sc.sid, sc.label, sc.fault, robots,
                             round(t_on, 1), round(t_off, 1), radius))
    return out


def pick_zone(poses, centre_robot, radius_m, exclude=()):
    """Robots within radius_m of centre_robot (itself included), from {robot: (x, y)}."""
    if centre_robot not in poses:
        return ()
    cx, cy = poses[centre_robot]
    return tuple(sorted((r for r, (x, y) in poses.items()
                         if r not in exclude and (x - cx) ** 2 + (y - cy) ** 2 <= radius_m ** 2),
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
