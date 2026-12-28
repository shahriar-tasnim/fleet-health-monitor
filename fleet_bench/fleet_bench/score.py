"""Score a monitor's alerts against labelled incidents. No ROS imports, ever.

    python -m fleet_bench.score --incidents incidents.json --alerts alerts.jsonl \
        --robots 10 --hours 2 [--json result.json]

An alert is {t, robot, label, root}: when it fired, which robot it was raised on, the class
the monitor gave it ("" if none) and the robot it blames ("" means the robot it was raised
on). --alerts also accepts the existing monitor's fleet/events log (HealthEvent rows); those
are converted with alerts_from_health_events.

Matching: an alert belongs to an incident when it fires between the incident's start and
its end + grace_s and names one of the incident's robots. If several incidents fit, the one
that started last before the alert wins. Alerts on a benign incident (congestion) or on none
count as false alarms.

Metrics (see the benchmark plan): event recall over non-benign incidents, alert precision,
F1, detection latency (median, p90), false alarms per robot-hour, classification macro-F1,
root-cause accuracy (where several robots are at the cause, blaming any of them is right), alerts per detected incident, and the peak number of alerts in any
10-minute window (ISA 18.2 treats more than 10 per operator as a flood).
"""
import argparse
import json
from dataclasses import dataclass

from .labels import Incident
from .scenarios import BENIGN, COMMS_LOSS, ESTOP, SINGLE_FAULT, SINGLE_STOP
from .vda import read_jsonl

UNCLASSIFIED = "unclassified"
FLOOD_WINDOW_S = 600.0


@dataclass(frozen=True)
class Alert:
    t: float
    robot: str
    label: str = ""
    root: str = ""

    @property
    def blamed(self):
        return self.root or self.robot


# The existing V2 monitor's fault types, as benchmark classes. JAM and NO_PROGRESS say that
# something is stuck but not why, so they count as detected but unclassified.
V2_FAULT_LABEL = {
    "MOTOR_STALL": SINGLE_STOP, "SENSOR_FREEZE": SINGLE_FAULT, "LOW_BATTERY": SINGLE_FAULT,
    "ESTOP": ESTOP, "HEARTBEAT_TIMEOUT": COMMS_LOSS, "JAM": "", "NO_PROGRESS": "",
}


def alerts_from_health_events(rows):
    """Alerts from fleet/events rows ({robot, fault, detail, stamp, ...}): one per raise."""
    out = []
    for r in rows:
        fault = r.get("fault") or ""
        if fault and r.get("detail", "").startswith("raised"):
            out.append(Alert(float(r["stamp"]), r["robot"], V2_FAULT_LABEL.get(fault, "")))
    return out


def _alert_from_dict(d):
    return Alert(float(d["t"]), d["robot"], d.get("label", ""), d.get("root", ""))


def load_alerts(path):
    rows = read_jsonl(path)
    if rows and "stamp" in rows[0] and "fault" in rows[0]:
        return alerts_from_health_events(rows)
    return [_alert_from_dict(d) for d in rows]


def _pct(xs, q):
    if not xs:
        return None
    xs = sorted(xs)
    k = (len(xs) - 1) * q
    lo, hi = int(k), min(int(k) + 1, len(xs) - 1)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def _macro_f1(pairs):
    """pairs = [(true, predicted)]; macro-F1 over the true classes present."""
    classes = sorted({t for t, _ in pairs})
    if not classes:
        return None, {}
    per = {}
    for c in classes:
        tp = sum(1 for t, p in pairs if t == c and p == c)
        fp = sum(1 for t, p in pairs if t != c and p == c)
        fn = sum(1 for t, p in pairs if t == c and p != c)
        prec = tp / (tp + fp) if tp + fp else 0.0
        rec = tp / (tp + fn) if tp + fn else 0.0
        per[c] = 2 * prec * rec / (prec + rec) if prec + rec else 0.0
    return sum(per.values()) / len(per), per


def match(incidents, alerts, grace_s=10.0):
    """{incident iid: [alerts]} and the list of alerts that matched nothing."""
    by_inc = {i.iid: [] for i in incidents}
    unmatched = []
    for a in sorted(alerts, key=lambda a: a.t):
        fits = [i for i in incidents if i.start <= a.t <= i.end + grace_s
                and (a.robot in i.affected or a.blamed in i.affected
                     or a.robot in i.causes or a.blamed in i.causes)]
        if fits:
            by_inc[max(fits, key=lambda i: (i.start, i.iid)).iid].append(a)
        else:
            unmatched.append(a)
    return by_inc, unmatched


def score(incidents, alerts, robots, hours, grace_s=10.0):
    by_inc, unmatched = match(incidents, alerts, grace_s)
    real = [i for i in incidents if i.label not in BENIGN]
    benign_alerts = sum(len(by_inc[i.iid]) for i in incidents if i.label in BENIGN)
    false_alarms = len(unmatched) + benign_alerts
    detected = [i for i in real if by_inc[i.iid]]
    true_alerts = sum(len(by_inc[i.iid]) for i in real)
    recall = len(detected) / len(real) if real else None
    precision = true_alerts / len(alerts) if alerts else None
    f1 = (2 * precision * recall / (precision + recall)
          if precision and recall else (0.0 if real and alerts else None))
    lat = [max(0.0, by_inc[i.iid][0].t - i.start) for i in detected]
    pairs = [(i.label, by_inc[i.iid][0].label or UNCLASSIFIED) for i in detected]
    macro, per_class = _macro_f1(pairs)
    with_root = [i for i in detected if i.causes]
    root_ok = sum(1 for i in with_root if by_inc[i.iid][0].blamed in i.causes)
    ts = sorted(a.t for a in alerts)
    peak, j = 0, 0
    for k, t in enumerate(ts):
        while ts[j] < t - FLOOD_WINDOW_S:
            j += 1
        peak = max(peak, k - j + 1)
    by_label, by_scenario = {}, {}
    for i in real:
        for table, key in ((by_label, i.label), (by_scenario, i.sid or i.source)):
            s = table.setdefault(key, {"incidents": 0, "detected": 0})
            s["incidents"] += 1
            s["detected"] += bool(by_inc[i.iid])
    return {
        "incidents": len(real), "benign_incidents": len(incidents) - len(real),
        "alerts": len(alerts), "detected": len(detected),
        "recall": recall, "precision": precision, "f1": f1,
        "latency_median_s": _pct(lat, 0.5), "latency_p90_s": _pct(lat, 0.9),
        "false_alarms": false_alarms,
        "false_alarms_per_robot_hour": false_alarms / (robots * hours) if robots and hours
        else None,
        "classification_macro_f1": macro, "classification_f1_by_class": per_class,
        "root_cause_accuracy": root_ok / len(with_root) if with_root else None,
        "alerts_per_detected_incident": true_alerts / len(detected) if detected else None,
        "peak_alerts_per_10min": peak,
        "by_label": by_label,
        "by_scenario": by_scenario,
    }


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--incidents", required=True, help="incidents.json from fleet_bench.labels")
    p.add_argument("--alerts", required=True, help="alerts JSONL, or the monitor's events log")
    p.add_argument("--robots", type=int, required=True)
    p.add_argument("--hours", type=float, required=True)
    p.add_argument("--grace-s", type=float, default=10.0)
    p.add_argument("--json", help="write the result here as well")
    a = p.parse_args(argv)
    with open(a.incidents, encoding="utf-8") as f:
        incidents = [Incident.from_dict(d) for d in json.load(f)]
    result = score(incidents, load_alerts(a.alerts), a.robots, a.hours, a.grace_s)
    text = json.dumps(result, indent=1)
    print(text)
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            f.write(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
