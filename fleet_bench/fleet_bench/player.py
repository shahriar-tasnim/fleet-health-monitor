"""Play an injection schedule against a running fleet. No ROS imports, ever.

The ROS wrapper (fleet_sim bench_injector) calls tick(now, poses) a few times a second and
carries out the actions it returns. Schedule times are seconds from the first tick; the
applied records carry the absolute times the actions were taken, which is what the labeller
needs.
"""
import random
from dataclasses import dataclass, replace

from .scenarios import Injection, pick_nearest, pick_zone

# Faults the monitor latches until an operator clears them, plus JAM, which it latches on a
# robot that stays jammed too long. Cleared after each injection so the next run is clean.
LATCHING = ("MOTOR_STALL", "ESTOP", "JAM")


@dataclass(frozen=True)
class Action:
    kind: str           # "on", "off" (inject_fault) or "clear" (/fleet/clear_fault)
    robot: str
    fault: str


class Player:
    def __init__(self, injections, seed=0):
        self.pending = sorted(injections, key=lambda i: i.t_on)
        self.active = []                    # applied Injection with absolute t_on
        self.applied = []                   # finished, absolute times: for the labeller
        self.t0 = None
        self.rng = random.Random(seed)
        self.skipped = []

    @property
    def done(self):
        return not self.pending and not self.active

    def tick(self, now, poses):
        """Actions due at `now`. poses = {robot: (x, y)}, latest known."""
        if self.t0 is None:
            self.t0 = now
        rel, actions = now - self.t0, []
        for inj in [i for i in self.active if now >= self.t0 + i.t_off_rel]:
            self.active.remove(inj)
            clears = [f for f in LATCHING if f in (inj.fault, "JAM")]
            for r in inj.robots:
                actions.append(Action("off", r, inj.fault))
                actions += [Action("clear", r, f) for f in clears]
            self.applied.append(replace(inj.injection, t_off=round(now, 3)))
        busy = {r for i in self.active for r in i.robots}
        while self.pending and self.pending[0].t_on <= rel:
            inj = self.pending.pop(0)
            robots = inj.robots
            if not robots:                                  # zone or pair: choose now
                # Leave alone robots a fixed injection will need before this one ends.
                reserved = busy | {r for p in self.pending if p.robots and p.t_on < inj.t_off
                                   for r in p.robots}
                centres = sorted((r for r in poses if r not in reserved),
                                 key=lambda r: (len(r), r))
                self.rng.shuffle(centres)
                for c in centres:
                    robots = (pick_nearest(poses, c, inj.pick, inj.zone_radius_m, reserved)
                              if inj.pick else pick_zone(poses, c, inj.zone_radius_m, reserved))
                    if robots or not inj.pick:
                        break
            if not robots or any(r in busy for r in robots):
                self.skipped.append(inj)
                continue
            busy |= set(robots)
            actions += [Action("on", r, inj.fault) for r in robots]
            applied = replace(inj, robots=tuple(robots), t_on=round(now, 3))
            self.active.append(_Running(applied, inj.t_off))
        return actions


@dataclass
class _Running:
    injection: Injection
    t_off_rel: float

    @property
    def robots(self):
        return self.injection.robots

    @property
    def fault(self):
        return self.injection.fault
