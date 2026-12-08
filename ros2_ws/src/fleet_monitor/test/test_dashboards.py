"""The provisioned Grafana dashboards: valid, wired to real metrics and datasources, and the
floor map up to date with the factory plan (regenerate with tools/make_floor_map.py)."""
import importlib.util
import json
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[4]
TELEMETRY = ROOT / "telemetry"
DASHBOARDS = TELEMETRY / "grafana" / "dashboards"
pytestmark = pytest.mark.skipif(not DASHBOARDS.is_dir(), reason="repo telemetry/ not found")


def load(name):
    return json.loads((DASHBOARDS / name).read_text())


def generator():
    spec = importlib.util.spec_from_file_location("make_floor_map",
                                                  ROOT / "tools" / "make_floor_map.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_every_dashboard_parses_with_a_unique_uid():
    uids = [load(p.name)["uid"] for p in DASHBOARDS.glob("*.json")]
    assert sorted(uids) == ["fleet-floor-map", "fleet-health"]


def test_provisioning_points_at_the_dashboards_and_datasources():
    provider = (TELEMETRY / "grafana/provisioning/dashboards/fleet.yml").read_text()
    assert "path: /var/lib/grafana/dashboards" in provider
    compose = (TELEMETRY / "docker-compose.yml").read_text()
    assert "./grafana/dashboards:/var/lib/grafana/dashboards" in compose
    assert "GF_DASHBOARDS_MIN_REFRESH_INTERVAL: 1s" in compose     # the map refreshes at 1 s
    datasources = (TELEMETRY / "grafana/provisioning/datasources/prometheus.yml").read_text()
    provisioned = set(re.findall(r"uid: (\S+)", datasources))
    for name in ("fleet.json", "floor_map.json"):
        used = {t["datasource"]["uid"] for p in load(name)["panels"]
                for t in p.get("targets", [])}
        assert used <= provisioned, f"{name} uses unprovisioned datasources {used - provisioned}"


def test_floor_map_is_up_to_date_with_the_factory_plan():
    expected = generator().render()
    assert (DASHBOARDS / "floor_map.json").read_text() == expected, \
        "run: python tools/make_floor_map.py"


def test_floor_map_queries_metrics_the_monitor_exports():
    pytest.importorskip("prometheus_client")
    from fleet_monitor import telemetry
    exporter = telemetry.MetricsExporter(port=None)
    exporter.update_poses({"r1": (0.0, 0.0, 0.0)})
    exporter.update([{"robot": "r1", "state": "HEALTHY", "battery_pct": 50.0}])
    exported = {line.split("{")[0].split(" ")[0] for line in exporter.text().splitlines()
                if line and not line.startswith("#")}
    dash = load("floor_map.json")
    for panel in dash["panels"]:
        for target in panel.get("targets", []):
            if "expr" in target:
                for metric in re.findall(r"\b(robot_\w+|fault_events_total)\b", target["expr"]):
                    assert metric in exported, metric


def test_map_frames_and_series_line_up():
    gen = generator()
    panel = load("floor_map.json")["panels"][0]
    assert panel["type"] == "xychart" and panel["pluginVersion"]   # else options get migrated
    refs = {t["refId"] for t in panel["targets"]}
    assert {r for f in gen.FRAMES for r in f.removeprefix("merge-").split("-")} == refs
    frames = [s["frame"]["matcher"]["options"] for s in panel["options"]["series"]]
    assert set(frames) == set(range(len(gen.FRAMES)))     # every frame drawn


def test_floor_map_rings_robots_that_wait_for_another_robot():
    panel = load("floor_map.json")["panels"][0]
    ring = next(s for s in panel["options"]["series"] if s["name"]["fixed"] == "blocked")
    robots = next(s for s in panel["options"]["series"] if s["name"]["fixed"] == "robots")
    assert ring["frame"] == robots["frame"]               # same rows: never a missing frame
    assert any("robot_blocked_s" in t.get("expr", "") for t in panel["targets"])
    looks = {o["matcher"]["options"]: o["properties"] for o in panel["fieldConfig"]["overrides"]}
    props = {p["id"]: p["value"] for p in looks["y_blocked"]}
    assert props["custom.fillOpacity"] == 0                # hollow: a ring round the dot


def test_dashboards_link_to_each_other():
    health, floor = load("fleet.json"), load("floor_map.json")
    assert any(link.get("url") == "/d/fleet-floor-map" for link in health.get("links", []))
    assert any(link.get("url") == "/d/fleet-health" for link in floor.get("links", []))


def test_both_dashboards_list_unacknowledged_alerts_from_fleet_alerts():
    pytest.importorskip("rclpy")
    from fleet_core.alerts import AlertManager
    from fleet_monitor.alerts_node import metrics_text
    am = AlertManager()
    am.on_event("r1", "ESTOP", "raised", 0.0)
    exported = {line.split("{")[0] for line in metrics_text(am, {}).splitlines()
                if line and not line.startswith("#")}
    for name in ("fleet.json", "floor_map.json"):
        [panel] = [p for p in load(name)["panels"] if p["title"].startswith("Active alerts")]
        assert panel["type"] == "table"
        metric = re.findall(r"\b(fleet_alert_\w+)", panel["targets"][0]["expr"])
        assert metric and set(metric) <= exported, name
        links = [p for o in panel["fieldConfig"]["overrides"] for p in o["properties"]
                 if p["id"] == "links"]
        assert links, f"{name}: runbook link missing"


def test_fleet_health_alerts_panel_is_up_to_date():
    gen = generator()
    health = load("fleet.json")
    assert gen.health_with_alerts(health) == health, "run: python tools/make_floor_map.py"


def test_telemetry_stack_has_a_local_ntfy_and_scrapes_the_alerts():
    compose = (TELEMETRY / "docker-compose.yml").read_text()
    assert "image: binwiederhier/ntfy" in compose and '"8090:80"' in compose
    assert "NTFY_AUTH" not in compose                 # no accounts: anyone local may subscribe
    prometheus = (TELEMETRY / "prometheus.yml").read_text()
    assert "host.docker.internal:8002" in prometheus
