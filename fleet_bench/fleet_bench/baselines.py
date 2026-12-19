"""Baseline monitors B1 to B5. Each reads the same telemetry as the reference detector.

    python -m fleet_bench.baselines --monitor B2 --param timeout_s=30 \
        --telemetry telemetry.jsonl --out alerts_B2.jsonl

Like fleet_bench.detector, they see only VDA 5050-shaped state records and write alerts
{t, robot, label, root}. All but B3 are per robot and unclassified (label ""), as such rules
are in practice: an alert says "this robot looks wrong", not why, and blames the robot it is
raised on. Each alert is raised when its condition starts to hold and re-armed once the
condition clears, so a robot that stays stuck raises one alert, not one per tick.

B1  Speed below `speed` m/s for `timeout_s` (the typical dashboard rule).
B2  No progress for `timeout_s`: over the last `timeout_s` the robot never got more than
    `min_progress_m` from where it was (moving back and forth does not count as progress).
    The telemetry carries no task progress, so net displacement stands in for it.
B3  B2, plus what a VDA 5050 state message itself reports: safetyState.eStop -> estop,
    a non-empty `errors` list -> single_fault, no state message for `silent_s` -> comms_loss,
    battery at or below `battery_low_pct` -> single_fault. The best a standards-based rule
    set can do.
B4  Isolation Forest (scikit-learn) on per-robot telemetry features over a sliding window,
    fitted on the first `train_s` of the run (before the first injection; schedules keep a
    warm-up) or on a separate fault-free run. Alert after `persist_ticks` anomalous ticks.
B5  Progress Kalman filter with a stall gate, after Cline, Macaranas and Farzan 2026
    (arXiv:2603.14622): a constant-velocity Kalman filter on a progress signal, a windowed
    normalised-innovation-squared (NIS) test, a low-rate stall gate, an uncertainty gate and
    healthy -> suspect -> fault debounce. Adapted to telemetry without tasks: progress is the
    distance driven along the robot's own heading (signed, so reversing undoes it), in units
    of `nominal_speed` x seconds, so a healthy robot's rate is about 1.
"""
import argparse
import json
import math
from collections import deque
from dataclasses import asdict, dataclass

from .scenarios import COMMS_LOSS, ESTOP, SINGLE_FAULT
from .vda import read_jsonl


def _sorted(records):
    return sorted(records, key=lambda r: (float(r["timestamp"]), r["serialNumber"]))


def _alert(t, rid, label=""):
    return {"t": round(float(t), 3), "robot": rid, "label": label, "root": rid}


class _Latch:
    """Raises once when a (robot, kind) condition starts, re-arms when it clears."""

    def __init__(self):
        self.on = set()

    def update(self, key, active):
        if active and key not in self.on:
            self.on.add(key)
            return True
        if not active:
            self.on.discard(key)
        return False


def _speed(rec):
    v = rec["velocity"]
    return math.hypot(float(v["vx"]), float(v["vy"]))


def _xy(rec):
    p = rec["agvPosition"]
    return float(p["x"]), float(p["y"])


# ---- B1 -----------------------------------------------------------------------------------
@dataclass
class B1Config:
    speed: float = 0.03
    timeout_s: float = 30.0


def b1(records, cfg=None):
    cfg = cfg or B1Config()
    slow_since, latch, out = {}, _Latch(), []
    for rec in _sorted(records):
        rid, t = rec["serialNumber"], float(rec["timestamp"])
        if _speed(rec) < cfg.speed:
            slow_since.setdefault(rid, t)
        else:
            slow_since.pop(rid, None)
        stuck = rid in slow_since and t - slow_since[rid] >= cfg.timeout_s
        if latch.update(rid, stuck):
            out.append(_alert(t, rid))
    return out


# ---- B2 -----------------------------------------------------------------------------------
@dataclass
class B2Config:
    timeout_s: float = 30.0
    min_progress_m: float = 0.3


class _Progress:
    """Per robot: has it got more than min_progress_m from any point of the last window?"""

    def __init__(self, timeout_s, min_progress_m):
        self.timeout_s, self.min_m = timeout_s, min_progress_m
        self.track = {}

    def stuck(self, rid, t, xy):
        tr = self.track.setdefault(rid, deque())
        tr.append((t, xy))
        while tr and tr[0][0] < t - self.timeout_s:
            tr.popleft()
        if t - tr[0][0] < self.timeout_s - 0.75:     # window not full yet (2 Hz reports)
            return False
        x0, y0 = tr[0][1]
        return max(math.dist((x0, y0), p) for _, p in tr) <= self.min_m


def b2(records, cfg=None):
    cfg = cfg or B2Config()
    prog, latch, out = _Progress(cfg.timeout_s, cfg.min_progress_m), _Latch(), []
    for rec in _sorted(records):
        rid, t = rec["serialNumber"], float(rec["timestamp"])
        if latch.update(rid, prog.stuck(rid, t, _xy(rec))):
            out.append(_alert(t, rid))
    return out


# ---- B3 -----------------------------------------------------------------------------------
@dataclass
class B3Config:
    timeout_s: float = 30.0
    min_progress_m: float = 0.3
    silent_s: float = 3.0
    battery_low_pct: float = 15.0


def b3(records, cfg=None):
    cfg = cfg or B3Config()
    prog, latch, out = _Progress(cfg.timeout_s, cfg.min_progress_m), _Latch(), []
    last_seen, tick = {}, 0.5
    recs = _sorted(records)
    next_check = float(recs[0]["timestamp"]) if recs else 0.0
    for rec in recs:
        rid, t = rec["serialNumber"], float(rec["timestamp"])
        while t >= next_check:                          # silence needs a clock, not a record
            newest = max(last_seen.values(), default=next_check)
            for other, seen in last_seen.items():
                silent = next_check - seen >= cfg.silent_s and newest - seen >= cfg.silent_s
                if latch.update((other, COMMS_LOSS), silent):
                    out.append(_alert(next_check, other, COMMS_LOSS))
            next_check += tick
        last_seen[rid] = t
        latch.update((rid, COMMS_LOSS), False)
        estop = rec.get("safetyState", {}).get("eStop", "NONE") != "NONE"
        errors = bool(rec.get("errors"))
        battery = float(rec["batteryState"]["batteryCharge"]) <= cfg.battery_low_pct
        stuck = prog.stuck(rid, t, _xy(rec))
        if latch.update((rid, ESTOP), estop):
            out.append(_alert(t, rid, ESTOP))
        if latch.update((rid, "errors"), errors):
            out.append(_alert(t, rid, SINGLE_FAULT))
        if latch.update((rid, "battery"), battery):
            out.append(_alert(t, rid, SINGLE_FAULT))
        # A robot already reported as E-stopped or faulty is not reported again as stuck.
        if latch.update((rid, "stuck"), stuck and not estop and not errors):
            out.append(_alert(t, rid))
    return out


# ---- B4 -----------------------------------------------------------------------------------
@dataclass
class B4Config:
    window_s: float = 10.0
    train_s: float = 110.0          # schedules start injecting after a 120 s warm-up
    contamination: float = 0.01
    persist_ticks: int = 6          # 3 s of anomalous ticks at 2 Hz
    clear_ticks: int = 10
    seed: int = 0


FEATURES = ("mean_speed", "path_m", "net_m", "stopped_frac", "battery_rate", "report_gap_s",
            "estop", "nearest_m")


def _features(records, window_s):
    """[(t, robot, feature vector)], one per record, from the last window_s of that robot."""
    tracks, latest, rows = {}, {}, []
    for rec in _sorted(records):
        rid, t = rec["serialNumber"], float(rec["timestamp"])
        xy, spd = _xy(rec), _speed(rec)
        bat = float(rec["batteryState"]["batteryCharge"])
        tr = tracks.setdefault(rid, deque())
        gap = t - tr[-1][0] if tr else 0.5
        tr.append((t, xy, spd, bat))
        while tr and tr[0][0] < t - window_s:
            tr.popleft()
        latest[rid] = xy
        path = sum(math.dist(a[1], b[1]) for a, b in zip(tr, list(tr)[1:], strict=False))
        dt = max(tr[-1][0] - tr[0][0], 0.5)
        nearest = min((math.dist(xy, p) for o, p in latest.items() if o != rid), default=10.0)
        rows.append((t, rid, [
            sum(s for _, _, s, _ in tr) / len(tr), path, math.dist(tr[0][1], xy),
            sum(1 for _, _, s, _ in tr if s < 0.03) / len(tr), (bat - tr[0][3]) / dt, gap,
            float(rec.get("safetyState", {}).get("eStop", "NONE") != "NONE"), min(nearest, 10.0),
        ]))
    return rows


def b4(records, cfg=None, train_records=None):
    try:
        from sklearn.ensemble import IsolationForest
    except ImportError as e:                            # pragma: no cover
        raise SystemExit("B4 needs scikit-learn: pip install -e 'fleet_bench[ml]'") from e
    cfg = cfg or B4Config()
    rows = _features(records, cfg.window_s)
    if train_records is not None:
        train = [f for _, _, f in _features(train_records, cfg.window_s)]
    else:
        t0 = rows[0][0] if rows else 0.0
        train = [f for t, _, f in rows if t - t0 <= cfg.train_s and t - t0 >= cfg.window_s]
    if len(train) < 20:
        return []
    model = IsolationForest(contamination=cfg.contamination, random_state=cfg.seed)
    model.fit(train)
    flags = model.predict([f for _, _, f in rows])      # -1 = anomaly
    run, calm, raised, out = {}, {}, set(), []
    for (t, rid, _), flag in zip(rows, flags, strict=True):
        if flag < 0:
            run[rid], calm[rid] = run.get(rid, 0) + 1, 0
        else:
            run[rid], calm[rid] = 0, calm.get(rid, 0) + 1
            if calm[rid] >= cfg.clear_ticks:
                raised.discard(rid)
        if run[rid] >= cfg.persist_ticks and rid not in raised:
            raised.add(rid)
            out.append(_alert(t, rid))
    return out


# ---- B5 -----------------------------------------------------------------------------------
@dataclass
class B5Config:
    nominal_speed: float = 0.34     # m/s, cruise speed of the sim robots
    sigma_r: float = 0.1            # progress measurement noise (units of nominal_speed x s);
                                    # 0.1 gives mean NIS near 1 on healthy runs, as in the paper
    q_rate: float = 0.05            # process noise on the rate, per s
    alpha_tau: float = 6.63         # chi-square(1) at alpha = 0.01
    nis_window: int = 15            # samples averaged in the NIS test
    stall_rate: float = 0.1         # stall gate: rate below this (healthy is about 1) ...
    stall_samples: int = 6          # ... for this many samples (3 s at 2 Hz)
    max_trace: float = 25.0         # uncertainty gate: no new faults while trace(P) is above
    k_suspect: int = 4              # trigger samples to go healthy -> suspect
    k_fault: int = 10               # trigger samples to go suspect -> fault (5 s at 2 Hz)
    k_out: int = 6                  # quiet samples to go back to healthy


class _KF:
    """Constant-velocity Kalman filter on (progress, rate), with the Cline et al. gates."""

    def __init__(self, cfg):
        self.c = cfg
        self.x = [0.0, 0.0]
        self.P = [[1.0, 0.0], [0.0, 1.0]]
        self.nis = deque(maxlen=cfg.nis_window)
        self.slow = 0
        self.trig = 0
        self.quiet = 0
        self.state = "healthy"

    def step(self, z, dt):
        c = self.c
        (p00, p01), (_, p11) = self.P
        x0, x1 = self.x[0] + dt * self.x[1], self.x[1]  # predict
        q = c.q_rate * dt
        p00, p01, p11 = (p00 + 2 * dt * p01 + dt * dt * p11 + q * dt * dt / 3,
                         p01 + dt * p11 + q * dt / 2, p11 + q)
        r = c.sigma_r ** 2
        s = p00 + r                                     # update with progress z
        y = z - x0
        k0, k1 = p00 / s, p01 / s
        self.x = [x0 + k0 * y, x1 + k1 * y]
        self.P = [[(1 - k0) * p00, (1 - k0) * p01], [(1 - k0) * p01, p11 - k1 * p01]]
        self.nis.append(y * y / s)
        self.slow = self.slow + 1 if abs(self.x[1]) < c.stall_rate else 0
        nis_bad = len(self.nis) == self.nis.maxlen and sum(self.nis) / len(self.nis) > c.alpha_tau
        trigger = nis_bad or self.slow >= c.stall_samples
        uninformative = self.P[0][0] + self.P[1][1] > c.max_trace
        if trigger:
            self.trig, self.quiet = self.trig + 1, 0
        else:
            self.trig, self.quiet = 0, self.quiet + 1
        before = self.state
        if self.state == "healthy" and self.trig >= c.k_suspect:
            self.state = "suspect"
        if self.state == "suspect" and self.trig >= c.k_fault and not uninformative:
            self.state = "fault"
        if self.state != "healthy" and self.quiet >= c.k_out:
            self.state = "healthy"
        return before != "fault" and self.state == "fault"


def b5(records, cfg=None):
    cfg = cfg or B5Config()
    filters, last, progress, out = {}, {}, {}, []
    for rec in _sorted(records):
        rid, t = rec["serialNumber"], float(rec["timestamp"])
        x, y = _xy(rec)
        th = float(rec["agvPosition"]["theta"])
        if rid not in last:
            filters[rid], progress[rid], last[rid] = _KF(cfg), 0.0, (t, x, y)
            continue
        t0, x0, y0 = last[rid]
        dt = t - t0
        if dt <= 0:
            continue
        progress[rid] += ((x - x0) * math.cos(th) + (y - y0) * math.sin(th)) / cfg.nominal_speed
        last[rid] = (t, x, y)
        if filters[rid].step(progress[rid], dt):
            out.append(_alert(t, rid))
    return out


# ---- registry and CLI ---------------------------------------------------------------------
MONITORS = {"B1": (b1, B1Config), "B2": (b2, B2Config), "B3": (b3, B3Config),
            "B4": (b4, B4Config), "B5": (b5, B5Config)}


def run_monitor(name, records, params=None, train_records=None):
    """Alerts from baseline `name` ("B1".."B5") with Config fields overridden by params."""
    fn, cfg_cls = MONITORS[name]
    cfg = cfg_cls(**{**asdict(cfg_cls()), **(params or {})})
    if name == "B4":
        return fn(records, cfg, train_records=train_records)
    return fn(records, cfg)


def _parse_params(items):
    out = {}
    for item in items or ():
        k, v = item.split("=", 1)
        out[k] = int(v) if v.lstrip("-").isdigit() else float(v)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--monitor", required=True, choices=sorted(MONITORS))
    ap.add_argument("--param", action="append", help="Config field override, e.g. timeout_s=60")
    ap.add_argument("--telemetry", required=True)
    ap.add_argument("--train", help="B4 only: fault-free telemetry to fit on")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    train = read_jsonl(a.train) if a.train else None
    alerts = run_monitor(a.monitor, read_jsonl(a.telemetry), _parse_params(a.param), train)
    with open(a.out, "w", encoding="utf-8") as f:
        f.writelines(json.dumps(al) + "\n" for al in alerts)
    print(f"{a.monitor}: {len(alerts)} alerts -> {a.out}")


if __name__ == "__main__":
    main()
