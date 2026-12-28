"""Ground-truth incidents from privileged simulator data. No ROS imports, ever.

    python -m fleet_bench.labels --privileged priv.jsonl --injections applied.jsonl \
        --out incidents.json

Two sources of truth, neither of which a monitor under test ever sees:

  * the injections the bench_injector actually applied (which robot, which fault, when), and
  * every robot's own `blocked_by` (who it waits for, from the merge locks and the queue
    logic in robot_node), logged on the privileged stream.

Injected incidents run from the injection to the later of its removal and the last moment a
robot was still queued behind the injected robot (the queue draining), capped at drain_s.
Their root is the injected robot; affected robots are those that queued behind it.

Emergent incidents are found from the blocked_by graph when no injection explains them: a
circle of robots each waiting for the next is a DEADLOCK; a queue of min_queue or more robots
behind one root is CONGESTION (benign) if it clears within jam_s, and otherwise a SINGLE_STOP
of its root. Either must last hold_s to count. jam_s comes from healthy traffic, not from any
monitor's score: over 5,310 queues in fault-free runs the longest lasted 29 s. An emergent queue
behind an injected robot, or a ring through one, belongs to that injection, not to a new
incident; `ring` records whether robots really waited for each other in a circle, so an S2
injection that never met an oncoming robot can be told apart from one that deadlocked.
"""
import argparse
import json
import os
from dataclasses import asdict, dataclass, field

from .scenarios import CONGESTION, DEADLOCK, SINGLE_STOP, Injection
from .vda import read_jsonl

JAM_S = 30.0                    # a queue that lasts this long is an incident

@dataclass
class Incident:
    iid: str
    label: str
    start: float
    end: float
    root: str                   # robot at the cause, "" if none (a deadlock ring has none)
    affected: tuple             # every robot involved, root included
    source: str                 # "injected" or "emergent"
    sid: str = ""
    ring: bool = False          # robots waited for each other in a circle (a real deadlock)
    roots: tuple = ()           # when several robots are at the cause (S3 pair, S6 zone):
                                # blaming any one of them is right. Empty: just `root`.

    @property
    def causes(self):
        """The robots that are right to blame (empty if none is)."""
        return tuple(self.roots) or ((self.root,) if self.root else ())

    def to_dict(self):
        d = asdict(self)
        d["affected"], d["roots"] = list(self.affected), list(self.roots)
        return d

    @classmethod
    def from_dict(cls, d):
        return cls(**{**d, "affected": tuple(d.get("affected") or ()),
                      "roots": tuple(d.get("roots") or ())})


@dataclass
class _Episode:
    label: str
    first: float
    last: float
    root: str
    members: set = field(default_factory=set)


def _order(r):
    return (len(r), r)


class Labeller:
    def __init__(self, injections, hold_s=15.0, min_queue=2, clear_s=5.0, drain_s=120.0,
                 stale_s=2.0, jam_s=JAM_S):
        self.inj = sorted(injections, key=lambda i: i.t_on)
        self.hold_s, self.min_queue, self.clear_s = hold_s, min_queue, clear_s
        self.drain_s, self.stale_s, self.jam_s = drain_s, stale_s, jam_s
        self.wait = {}                                  # robot -> (blocked_by, last row t)
        self.inj_affected = {i.iid: set(i.robots) for i in self.inj}
        self.inj_last = {i.iid: i.t_off for i in self.inj}
        self.inj_ring = {i.iid: False for i in self.inj}   # a waiting ring formed through it
        self.open = {}                                  # key -> _Episode
        self.done = []                                  # closed emergent episodes
        self.t = 0.0

    def feed(self, row):
        """One privileged record (see fleet_bench.vda.privileged_record), in time order."""
        t = float(row["t"])
        self.t = max(self.t, t)
        self.wait[row["robot"]] = (row.get("blocked_by") or "", t)
        self._step(self.t)

    def _step(self, t):
        # A wait counts from its own report's time, so rows of one instant arriving one robot
        # at a time do not stretch an incident past the last report that showed it.
        seen = {r: s for r, (b, s) in self.wait.items()
                if b and b != r and t - s <= self.stale_s}
        waiting = {r: self.wait[r][0] for r in seen}
        terminal, rings = {}, set()
        for r in waiting:
            chain, cur = [], r
            while cur in waiting and cur not in chain:
                chain.append(cur)
                cur = waiting[cur]
            if cur in chain:
                ring = frozenset(chain[chain.index(cur):])
                rings.add(ring)
                terminal[r] = ring
            else:
                terminal[r] = cur
        explained = set()
        for i in self.inj:                  # queues behind, and rings through, injected robots
            if not (i.t_on <= t <= i.t_off + self.drain_s):
                continue
            roots = set(i.robots)
            for r, term in terminal.items():
                if (term in roots) if isinstance(term, str) else bool(term & roots):
                    if not isinstance(term, str):
                        self.inj_ring[i.iid] = True
                    self.inj_affected[i.iid].add(r)
                    self.inj_last[i.iid] = max(self.inj_last[i.iid], seen[r])
                    explained.add(r)
        on = {}
        for ring in rings:
            if ring & explained:
                continue
            members = ring | {r for r, term in terminal.items() if term == ring}  # and its queue
            on[(DEADLOCK, ring)] = (min(ring, key=_order), members, max(seen[r] for r in ring))
        queues = {}
        for r, term in terminal.items():
            if isinstance(term, str) and r not in explained:
                queues.setdefault(term, set()).add(r)
        for root, q in queues.items():
            if len(q) >= self.min_queue:
                on[(CONGESTION, root)] = (root, q | {root}, max(seen[r] for r in q))
        for key, (root, members, last) in on.items():
            ep = self.open.get(key)
            if ep is None:
                self.open[key] = _Episode(key[0], last, last, root, set(members))
            else:
                ep.last = max(ep.last, last)
                ep.members |= members
        for key in [k for k, ep in self.open.items() if k not in on and t - ep.last > self.clear_s]:
            self.done.append(self.open.pop(key))

    def finish(self):
        """All incidents, sorted by start time."""
        self.done.extend(self.open.values())
        self.open = {}
        out = []
        for i in self.inj:
            end = min(max(i.t_off, self.inj_last[i.iid]), i.t_off + self.drain_s)
            # A wrong-way robot (S2) that met nobody head-on only blocked the lane: no ring,
            # so not a deadlock. It is a stop of that one robot.
            label = SINGLE_STOP if i.label == DEADLOCK and not self.inj_ring[i.iid] else i.label
            out.append(Incident(i.iid, label, i.t_on, end, i.robots[0] if len(i.robots) == 1
                                else "", tuple(sorted(self.inj_affected[i.iid], key=_order)),
                                "injected", i.sid, self.inj_ring[i.iid],
                                tuple(i.robots) if len(i.robots) > 1 else ()))
        n = 0
        for ep in sorted(self.done, key=lambda e: e.first):
            if ep.last - ep.first < self.hold_s:
                continue
            n += 1
            label = SINGLE_STOP if ep.label == CONGESTION and ep.last - ep.first >= self.jam_s \
                else ep.label
            out.append(Incident(f"e{n:03d}", label, ep.first, ep.last,
                                "" if ep.label == DEADLOCK else ep.root,
                                tuple(sorted(ep.members, key=_order)), "emergent",
                                ring=ep.label == DEADLOCK))
        return sorted(out, key=lambda x: (x.start, x.iid))


def label_run(privileged_rows, injections, **kw):
    lab = Labeller(injections, **kw)
    for row in sorted(privileged_rows, key=lambda r: r["t"]):
        lab.feed(row)
    return lab.finish()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--privileged", required=True, help="privileged JSONL from bench_recorder")
    p.add_argument("--injections", required=True, help="applied injections JSONL")
    p.add_argument("--out", required=True)
    p.add_argument("--hold-s", type=float, default=15.0)
    p.add_argument("--min-queue", type=int, default=2)
    a = p.parse_args(argv)
    inj = [Injection.from_dict(d) for d in read_jsonl(a.injections)]
    incidents = label_run(read_jsonl(a.privileged), inj, hold_s=a.hold_s,
                          min_queue=a.min_queue)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump([x.to_dict() for x in incidents], f, indent=1)
    print(f"{len(incidents)} incidents -> {a.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
