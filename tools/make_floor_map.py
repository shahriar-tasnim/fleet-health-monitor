"""Write the "Fleet Floor Map" Grafana dashboard from the warehouse layouts.

    python tools/make_floor_map.py          # rewrites telemetry/grafana/dashboards/floor_map.json
                                            # and the Active alerts panel in fleet.json

The lanes, dock and stations drawn on the map come from fleet_sim/factory_map.layout(), the same
plans the robots drive and the monitor uses for fault zones, for every layout in
fleet_sim/layouts/. Run this again after changing or adding a layout (a test fails if the
committed dashboard is out of date).

Every layout is in the dashboard, each row tagged with its layout name. A hidden variable,
$layout, reads the active layout from the monitor (fleet_layout_info{layout=...}), and a
filter keeps only that layout's rows, so the map follows a layout switch by itself.

The map is a Grafana XY chart with five series:
    lanes          the one-way loop and the two-way aisles, drawn as close-set grey dots
                   (a graph is not one line, so it is sampled every SAMPLE_M) (TestData CSV)
    dock           the charging dock, the same way, lighter (TestData CSV)
    stations       grey squares at stations and charging pads (TestData CSV)
    trail          small dots: every robot's pose over the dashboard range (2 min), by state
    robots         big dots: every robot's latest pose, coloured by robot_state
"""
import itertools
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "fleet_sim"))   # factory_map needs no ROS

from fleet_sim import factory_map as fm

OUT = ROOT / "telemetry" / "grafana" / "dashboards" / "floor_map.json"
UID = "fleet-floor-map"
HEALTH_UID = "fleet-health"
PROM = {"type": "prometheus", "uid": "prometheus"}
TESTDATA = {"type": "grafana-testdata-datasource", "uid": "testdata"}
# refIds of the frames the map panel ends up with, in order (merged frames are named merge-...).
FRAMES = ["merge-G-H-I-L", "merge-D-E-F", "A", "B", "C"]
LAYOUTS = fm.available()
SAMPLE_M = 0.08               # spacing of the dots that draw a lane
BLOCKED_S = 3                 # a robot waiting this long for another one gets a yellow ring
OFF_MAP = -100                # where the ring goes when it is not waiting (outside the axes)
# Axes: the walls of the largest hall (inside faces, metres).
_HALLS = [fm.load(n)["hall"] for n in LAYOUTS]
HALL_X = (min(h[0] for h in _HALLS), max(h[1] for h in _HALLS))
HALL_Y = (min(h[2] for h in _HALLS), max(h[3] for h in _HALLS))
# The active layout, from the monitor; with no monitor (no metric yet) the default layout.
LAYOUT_QUERY = (f'query_result(fleet_layout_info or label_replace(absent(fleet_layout_info), '
                f'"layout", "{fm.DEFAULT}", "", ""))')

# Same colours as the "Health state per robot" timeline on Fleet Health.
STATES = [("UNKNOWN", "blue"), ("HEALTHY", "green"), ("DEGRADED", "orange"),
          ("FAULTED", "red"), ("OFFLINE", "gray")]


def state_mappings():
    return [{"type": "range",
             "options": {"from": code - 0.5, "to": code + 0.5,
                         "result": {"text": text, "color": color, "index": code}}}
            for code, (text, color) in enumerate(STATES)]


def sample(polyline):
    """Points every SAMPLE_M along a polyline [(x, y), ...], ends included."""
    out = [polyline[0]]
    for (ax, ay), (bx, by) in itertools.pairwise(polyline):
        steps = max(1, math.ceil(math.dist((ax, ay), (bx, by)) / SAMPLE_M))
        out += [(ax + (bx - ax) * k / steps, ay + (by - ay) * k / steps)
                for k in range(1, steps + 1)]
    return out


def lane_points(plan):
    loop = [p for _, p in plan["lane"]]
    lines = [loop + loop[:1]] + [[p for _, p in a] for a in plan["aisles"]]
    return [("", p) for line in lines for p in sample(line)]


def dock_points(plan):
    return [("", p) for p in sample([p for _, p in plan["dock"]])]


def csv(rows):
    """TestData CSV: x, y, a name and the layout per point. rows: [(layout, name, (x, y))]."""
    return "x,y,name,layout\n" + "\n".join(
        f"{x:.2f},{y:.2f},{name},{layout}" for layout, name, (x, y) in rows)


def csv_target(ref, points_of):
    """One CSV frame with the points_of(plan) of every layout, tagged with the layout name.

    No alias: a named frame gets field display names like "lanes layout", and the layout
    filter matches on display name."""
    rows = [(n, name, p) for n in LAYOUTS for name, p in points_of(fm.layout(n))]
    return {"refId": ref, "datasource": TESTDATA, "scenarioId": "csv_content",
            "csvContent": csv(rows)}


def prom_target(ref, expr, instant):
    return {"refId": ref, "datasource": PROM, "expr": f"max by (robot) ({expr})",
            "format": "table", "instant": instant, "range": not instant,
            "interval": "2s", "legendFormat": "{{robot}}"}


def series(name, frame, x, y, color=None):
    s = {"name": {"fixed": name},
         "frame": {"matcher": {"id": "byIndex", "options": frame}},
         "x": {"matcher": {"id": "byName", "options": x}},
         "y": {"matcher": {"id": "byName", "options": y}}}
    if color:
        s["color"] = {"matcher": {"id": "byName", "options": color}}
    return s


def override(field, **props):
    return {"matcher": {"id": "byName", "options": field},
            "properties": [{"id": k.replace("__", "."), "value": v} for k, v in props.items()]}


def rename():
    """Prometheus value columns -> x, y, state, like the CSV frames."""
    names = {"Value #D": "x", "Value #E": "y", "Value #F": "state",
             "Value #G": "x", "Value #H": "y", "Value #I": "state", "Value #L": "y_blocked"}
    return {"id": "organize", "options": {"renameByName": names}}


def merge(refs):
    """Join the x, y and state queries of one robot series into one table (rows by time+robot)."""
    return {"id": "merge", "options": {},
            "filter": {"id": "byRefId", "options": f"/^({'|'.join(refs)})$/"}}


def only_active_layout():
    """Keep only the active layout's rows of the CSV frames."""
    return {"id": "filterByValue",
            "filter": {"id": "byRefId", "options": "/^(A|B|C)$/"},
            "options": {"type": "include", "match": "any", "filters": [
                {"fieldName": "layout",
                 "config": {"id": "equal", "options": {"value": "$layout"}}}]}}


def map_panel():
    # Frames after the transformations, in the order Grafana 13.2 puts them: robots (G+H+I),
    # trail (D+E+F), lanes, dock, stations. The dashboard test pins this order.
    targets = [
        csv_target("A", lane_points),
        csv_target("B", dock_points),
        csv_target("C", lambda plan: plan["stops"]),
        prom_target("D", "robot_x_m", instant=False),
        prom_target("E", "robot_y_m", instant=False),
        prom_target("F", "robot_state", instant=False),
        prom_target("G", "robot_x_m", instant=True),
        prom_target("H", "robot_y_m", instant=True),
        prom_target("I", "robot_state", instant=True),
        # The robot's y while it waits for another robot, else off the map: the ring series.
        # (Always one row per robot, so the frame never disappears and the series keep
        # their frame numbers.)
        prom_target("L", f"(robot_y_m and on (robot) robot_blocked_s > {BLOCKED_S}) or on (robot) "
                         f"(robot_y_m * 0 + {OFF_MAP})", instant=True),
    ]
    looks = [
        override("x", min=HALL_X[0], max=HALL_X[1], unit="lengthm"),
        override("y", min=HALL_Y[0], max=HALL_Y[1], unit="lengthm"),
        override("state", mappings=state_mappings()),
        override("y_blocked", min=HALL_Y[0], max=HALL_Y[1], unit="lengthm"),
    ]
    return {
        "id": 1, "type": "xychart",
        # Without pluginVersion Grafana treats the options as the pre-11.1 XY chart and
        # "migrates" them away (the panel then says No data).
        "pluginVersion": "13.2.7",
        "title": "Floor map: $layout (dots: robots now, trails: last 2 min, "
                 "yellow ring: waiting for another robot)",
        "datasource": {"type": "datasource", "uid": "-- Mixed --"},
        "gridPos": {"h": 19, "w": 17, "x": 0, "y": 0},
        "targets": targets,
        "transformations": [only_active_layout(), merge(["D", "E", "F"]),
                            merge(["G", "H", "I", "L"]), rename()],
        "options": {
            "mapping": "manual",
            "series": [
                series("lanes", FRAMES.index("A"), "x", "y"),
                series("dock", FRAMES.index("B"), "x", "y"),
                series("stations", FRAMES.index("C"), "x", "y"),
                series("trail", FRAMES.index("merge-D-E-F"), "x", "y", color="state"),
                series("robots", FRAMES.index("merge-G-H-I-L"), "x", "y", color="state"),
                series("blocked", FRAMES.index("merge-G-H-I-L"), "x", "y_blocked"),
            ],
            "legend": {"showLegend": False, "displayMode": "list", "placement": "bottom"},
            "tooltip": {"mode": "single", "sort": "none"},
        },
        "fieldConfig": {
            "defaults": {"custom": {"show": "points", "pointSize": {"fixed": 5},
                                    "pointShape": "circle", "fillOpacity": 60,
                                    "lineWidth": 2, "axisPlacement": "auto"}},
            "overrides": looks + series_looks(),
        },
    }


def series_looks():
    """Per-series drawing style, keyed on the y field of each series."""
    return [
        # The lanes and dock are close-set dots (they read as lines); the stations are squares.
        {"matcher": {"id": "byFrameRefID", "options": "A"},
         "properties": [{"id": "custom.pointSize.fixed", "value": 7},
                        {"id": "custom.fillOpacity", "value": 100},
                        {"id": "color", "value": {"mode": "fixed", "fixedColor": "#4a4d55"}}]},
        {"matcher": {"id": "byFrameRefID", "options": "B"},
         "properties": [{"id": "custom.pointSize.fixed", "value": 4},
                        {"id": "custom.fillOpacity", "value": 100},
                        {"id": "color", "value": {"mode": "fixed", "fixedColor": "#6e717b"}}]},
        {"matcher": {"id": "byFrameRefID", "options": "C"},
         "properties": [{"id": "custom.pointShape", "value": "square"},
                        {"id": "custom.pointSize.fixed", "value": 12},
                        {"id": "custom.fillOpacity", "value": 100},
                        {"id": "color", "value": {"mode": "fixed", "fixedColor": "#c7c9d1"}}]},
        {"matcher": {"id": "byFrameRefID", "options": "merge-D-E-F"},
         "properties": [{"id": "custom.pointSize.fixed", "value": 4},
                        {"id": "custom.fillOpacity", "value": 35}]},
        {"matcher": {"id": "byFrameRefID", "options": "merge-G-H-I-L"},
         "properties": [{"id": "custom.pointSize.fixed", "value": 20},
                        {"id": "custom.fillOpacity", "value": 100}]},
        # The ring: a bigger hollow yellow circle round a robot that is waiting.
        {"matcher": {"id": "byName", "options": "y_blocked"},
         "properties": [{"id": "custom.pointSize.fixed", "value": 34},
                        {"id": "custom.fillOpacity", "value": 0},
                        {"id": "custom.lineWidth", "value": 3},
                        {"id": "color", "value": {"mode": "fixed", "fixedColor": "#FADE2A"}}]},
    ]


def faults_panel():
    # A bar chart (not a bar gauge): it labels every bar with its zone, even when there is one.
    return {
        "id": 2, "type": "barchart", "title": "Faults by zone (last hour)",
        "datasource": PROM, "timeFrom": "1h",
        "gridPos": {"h": 11, "w": 7, "x": 17, "y": 0},
        "targets": [{"refId": "A", "datasource": PROM, "instant": True, "range": False,
                     "format": "table",
                     "expr": "sort_desc(round(sum by (zone) "
                             "(increase(fault_events_total[$__range]))) > 0)"}],
        "transformations": [{"id": "organize", "options": {
            "excludeByName": {"Time": True}, "renameByName": {"Value": "faults"}}}],
        "fieldConfig": {"defaults": {"unit": "none", "decimals": 0, "min": 0,
                                     "color": {"mode": "fixed", "fixedColor": "red"},
                                     "custom": {"fillOpacity": 70, "lineWidth": 1}},
                        "overrides": []},
        "options": {"orientation": "horizontal", "xField": "zone", "showValue": "always",
                    "barWidth": 0.6, "groupWidth": 0.7, "stacking": "none",
                    "legend": {"showLegend": False, "displayMode": "list",
                               "placement": "bottom"},
                    "tooltip": {"mode": "single", "sort": "none"}},
    }


def alerts_panel(panel_id, grid):
    """Unacknowledged alerts from fleet_alerts (fleet_alert_unacked), newest first, with a link
    to the runbook. The same panel is on Fleet Health (copied into fleet.json by --alerts)."""
    return {
        "id": panel_id, "type": "table", "title": "Active alerts (not acknowledged)",
        "datasource": PROM, "gridPos": grid,
        "description": "From fleet_alerts. Acknowledge with the Ack button on the ntfy "
                       "notification or in the fleet control panel; that stops escalation.",
        "targets": [{"refId": "A", "datasource": PROM, "instant": True, "range": False,
                     "format": "table", "expr": "fleet_alert_unacked * 1000"}],
        "transformations": [
            {"id": "organize", "options": {
                "excludeByName": {"Time": True, "__name__": True, "instance": True,
                                  "job": True, "id": True},
                "indexByName": {"severity": 0, "robot": 1, "fault": 2, "zone": 3,
                                "layout": 4, "Value": 5, "escalations": 6, "runbook": 7},
                "renameByName": {"Value": "since", "escalations": "reminders sent"}}},
            {"id": "sortBy", "options": {"sort": [{"field": "since", "desc": True}]}}],
        "fieldConfig": {
            "defaults": {"noValue": "No unacknowledged alerts",
                         "custom": {"align": "left", "cellOptions": {"type": "auto"}}},
            "overrides": [
                override("since", unit="dateTimeAsLocal"),
                {"matcher": {"id": "byName", "options": "severity"},
                 "properties": [
                     {"id": "custom.cellOptions", "value": {"type": "color-background"}},
                     {"id": "custom.width", "value": 90},
                     {"id": "mappings", "value": [{"type": "value", "options": {
                         "critical": {"color": "red", "index": 0},
                         "warning": {"color": "orange", "index": 1}}}]}]},
                {"matcher": {"id": "byName", "options": "runbook"},
                 "properties": [
                     {"id": "links", "value": [{"title": "Open the runbook",
                                                "url": "${__value.raw}",
                                                "targetBlank": True}]},
                     {"id": "mappings", "value": [{"type": "regex", "options": {
                         "pattern": ".*/(\\w+)\\.md$",
                         "result": {"text": "runbook: $1", "index": 0}}}]}]},
            ]},
        "options": {"showHeader": True, "cellHeight": "sm",
                    "footer": {"show": False, "reducer": ["sum"], "fields": ""}},
    }


def legend_panel():
    colours = {"blue": "#5794F2", "green": "#73BF69", "orange": "#FF9830", "red": "#F2495C",
               "gray": "#8e8e8e"}
    rows = "".join(
        f'<div><span style="display:inline-block;width:12px;height:12px;border-radius:6px;'
        f'background:{colours[c]};margin-right:8px"></span>{s}</div>' for s, c in STATES)
    return {
        "id": 3, "type": "text", "title": "Key",
        "gridPos": {"h": 8, "w": 7, "x": 17, "y": 11},
        "options": {"mode": "html", "content": (
            f'<div style="line-height:1.7">{rows}<p style="margin-top:8px">Thick grey: the '
            'one-way AMR loop (counter-clockwise) and the two-way aisles across it; thin: the '
            'charging dock; squares: stations and pads. The map shows the active warehouse '
            'layout (change it in the Fleet Health control panel). A yellow ring: the robot '
            f'has been waiting for another robot for over {BLOCKED_S} s (a queue, or its turn '
            'at a merge point). Hover a dot for the robot.</p>'
            f'<p><a href="/d/{HEALTH_UID}">Back to Fleet Health</a></p></div>')},
    }


def layout_variable():
    """$layout: the active layout's name, read from the monitor's fleet_layout_info."""
    return {"name": "layout", "label": "Layout", "type": "query", "hide": 2,
            "datasource": PROM, "definition": LAYOUT_QUERY,
            "query": {"query": LAYOUT_QUERY, "qryType": 3,
                      "refId": "PrometheusVariableQueryEditor-VariableQuery"},
            "regex": '/layout="([^"]+)"/', "refresh": 2, "sort": 0,
            "includeAll": False, "multi": False, "options": [],
            "current": {"text": fm.DEFAULT, "value": fm.DEFAULT}}


def dashboard():
    """The floor map dashboard, with every layout in fleet_sim/layouts/."""
    return {
        "uid": UID, "title": "Fleet Floor Map", "tags": ["fleet"],
        "timezone": "browser", "refresh": "1s",
        "time": {"from": "now-2m", "to": "now"},
        "timepicker": {"refresh_intervals": ["1s", "2s", "5s", "10s", "30s"]},
        "schemaVersion": 39, "version": 1, "editable": True,
        "links": [{"title": "Fleet Health", "type": "link", "url": f"/d/{HEALTH_UID}",
                   "icon": "dashboard", "tooltip": "State tiles, control panel, battery"}],
        "templating": {"list": [layout_variable()]},
        "panels": [map_panel(), faults_panel(), legend_panel(),
                   alerts_panel(4, {"h": 6, "w": 24, "x": 0, "y": 19})],
    }


def render():
    return json.dumps(dashboard(), indent=2, ensure_ascii=False) + "\n"


HEALTH = OUT.parent / "fleet.json"
HEALTH_ALERTS_GRID = {"h": 6, "w": 24, "x": 0, "y": 4}


def health_with_alerts(health):
    """Fleet Health with the Active alerts panel under the state tiles (added or refreshed)."""
    title = alerts_panel(0, {})["title"]
    panels = [p for p in health["panels"] if p.get("title") != title]
    if len(panels) == len(health["panels"]):        # first time: make room under the tiles
        for p in panels:
            if p["gridPos"]["y"] >= HEALTH_ALERTS_GRID["y"]:
                p["gridPos"]["y"] += HEALTH_ALERTS_GRID["h"]
    panel = alerts_panel(100, dict(HEALTH_ALERTS_GRID))
    panel.pop("id")
    panels.insert(5, panel)
    return dict(health, panels=panels)


if __name__ == "__main__":
    OUT.write_text(render())
    print(f"wrote {OUT.relative_to(ROOT)}")
    health = health_with_alerts(json.loads(HEALTH.read_text()))
    HEALTH.write_text(json.dumps(health, indent=2, ensure_ascii=False) + "\n")
    print(f"wrote {HEALTH.relative_to(ROOT)} (Active alerts panel)")
