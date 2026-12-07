"""Write the "Fleet Floor Map" Grafana dashboard from the factory floor plan.

    python tools/make_floor_map.py          # rewrites telemetry/grafana/dashboards/floor_map.json

The lane, dock and stations drawn on the map come from fleet_sim/factory_map.layout(), the same
plan the robots drive and the monitor uses for fault zones (dashboard() takes any plan of that
shape, so another warehouse layout can be drawn the same way), so run this again after changing it
(a test fails if the committed dashboard is out of date).

The map is a Grafana XY chart with five series:
    lane, dock     grey lines through the lane and charging dock nodes (TestData CSV)
    stations       grey squares at stations and charging pads (TestData CSV)
    trail          small dots: every robot's pose over the dashboard range (2 min), by state
    robots         big dots: every robot's latest pose, coloured by robot_state
"""
import json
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
FRAMES = ["merge-G-H-I", "merge-D-E-F", "A", "B", "C"]
HALL_X = (-7.0, 7.0)          # inside faces of the walls, metres
HALL_Y = (-5.0, 5.0)

# Same colours as the "Health state per robot" timeline on Fleet Health.
STATES = [("UNKNOWN", "blue"), ("HEALTHY", "green"), ("DEGRADED", "orange"),
          ("FAULTED", "red"), ("OFFLINE", "gray")]


def state_mappings():
    return [{"type": "range",
             "options": {"from": code - 0.5, "to": code + 0.5,
                         "result": {"text": text, "color": color, "index": code}}}
            for code, (text, color) in enumerate(STATES)]


def csv(points):
    """TestData CSV with x, y and a name per point."""
    return "x,y,name\n" + "\n".join(f"{x},{y},{name}" for name, (x, y) in points)


def csv_target(ref, points, alias):
    return {"refId": ref, "datasource": TESTDATA, "scenarioId": "csv_content",
            "csvContent": csv(points), "alias": alias}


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
             "Value #G": "x", "Value #H": "y", "Value #I": "state"}
    return {"id": "organize", "options": {"renameByName": names}}


def merge(refs):
    """Join the x, y and state queries of one robot series into one table (rows by time+robot)."""
    return {"id": "merge", "options": {},
            "filter": {"id": "byRefId", "options": f"/^({'|'.join(refs)})$/"}}


def map_panel(plan):
    # Frames after the transformations, in the order Grafana 13.2 puts them: robots (G+H+I),
    # trail (D+E+F), lane, dock, stations. The dashboard test pins this order.
    targets = [
        csv_target("A", plan["lane"] + plan["lane"][:1], "lane"),   # closed loop
        csv_target("B", plan["dock"], "dock"),
        csv_target("C", plan["stops"], "stations"),
        prom_target("D", "robot_x_m", instant=False),
        prom_target("E", "robot_y_m", instant=False),
        prom_target("F", "robot_state", instant=False),
        prom_target("G", "robot_x_m", instant=True),
        prom_target("H", "robot_y_m", instant=True),
        prom_target("I", "robot_state", instant=True),
    ]
    looks = [
        override("x", min=HALL_X[0], max=HALL_X[1], unit="lengthm"),
        override("y", min=HALL_Y[0], max=HALL_Y[1], unit="lengthm"),
        override("state", mappings=state_mappings()),
    ]
    return {
        "id": 1, "type": "xychart",
        # Without pluginVersion Grafana treats the options as the pre-11.1 XY chart and
        # "migrates" them away (the panel then says No data).
        "pluginVersion": "13.2.7",
        "title": "Floor map (dots: robots now, trails: last 2 min)",
        "datasource": {"type": "datasource", "uid": "-- Mixed --"},
        "gridPos": {"h": 19, "w": 17, "x": 0, "y": 0},
        "targets": targets,
        "transformations": [merge(["D", "E", "F"]), merge(["G", "H", "I"]), rename()],
        "options": {
            "mapping": "manual",
            "series": [
                series("lane", FRAMES.index("A"), "x", "y"),
                series("dock", FRAMES.index("B"), "x", "y"),
                series("stations", FRAMES.index("C"), "x", "y"),
                series("trail", FRAMES.index("merge-D-E-F"), "x", "y", color="state"),
                series("robots", FRAMES.index("merge-G-H-I"), "x", "y", color="state"),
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
        # The lane and dock are lines; the stations are squares on them.
        {"matcher": {"id": "byFrameRefID", "options": "A"},
         "properties": [{"id": "custom.show", "value": "lines"},
                        {"id": "custom.lineWidth", "value": 8},
                        {"id": "color", "value": {"mode": "fixed", "fixedColor": "#4a4d55"}}]},
        {"matcher": {"id": "byFrameRefID", "options": "B"},
         "properties": [{"id": "custom.show", "value": "lines"},
                        {"id": "custom.lineWidth", "value": 4},
                        {"id": "color", "value": {"mode": "fixed", "fixedColor": "#4a4d55"}},
                        {"id": "custom.lineStyle", "value": {"fill": "dash", "dash": [10, 10]}}]},
        {"matcher": {"id": "byFrameRefID", "options": "C"},
         "properties": [{"id": "custom.pointShape", "value": "square"},
                        {"id": "custom.pointSize.fixed", "value": 12},
                        {"id": "custom.fillOpacity", "value": 100},
                        {"id": "color", "value": {"mode": "fixed", "fixedColor": "#c7c9d1"}}]},
        {"matcher": {"id": "byFrameRefID", "options": "merge-D-E-F"},
         "properties": [{"id": "custom.pointSize.fixed", "value": 4},
                        {"id": "custom.fillOpacity", "value": 35}]},
        {"matcher": {"id": "byFrameRefID", "options": "merge-G-H-I"},
         "properties": [{"id": "custom.pointSize.fixed", "value": 20},
                        {"id": "custom.fillOpacity", "value": 100}]},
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
            f'<div style="line-height:1.7">{rows}<p style="margin-top:8px">Grey line: the '
            'one-way AMR lane (counter-clockwise); dashed: the charging dock; squares: '
            'stations and pads. Hover a dot for the robot.</p>'
            f'<p><a href="/d/{HEALTH_UID}">Back to Fleet Health</a></p></div>')},
    }


def dashboard(plan=None):
    """The dashboard for a floor plan (default: today's factory, factory_map.layout())."""
    plan = fm.layout() if plan is None else plan
    return {
        "uid": UID, "title": "Fleet Floor Map", "tags": ["fleet"],
        "timezone": "browser", "refresh": "1s",
        "time": {"from": "now-2m", "to": "now"},
        "timepicker": {"refresh_intervals": ["1s", "2s", "5s", "10s", "30s"]},
        "schemaVersion": 39, "version": 1, "editable": True,
        "links": [{"title": "Fleet Health", "type": "link", "url": f"/d/{HEALTH_UID}",
                   "icon": "dashboard", "tooltip": "State tiles, control panel, battery"}],
        "panels": [map_panel(plan), faults_panel(), legend_panel()],
    }


def render():
    return json.dumps(dashboard(), indent=2, ensure_ascii=False) + "\n"


if __name__ == "__main__":
    OUT.write_text(render())
    print(f"wrote {OUT.relative_to(ROOT)}")
