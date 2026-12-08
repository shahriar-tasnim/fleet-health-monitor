"""Switch test: run the real fleet under fleet_layout's supervisor, switch it through every
layout, and check that after each switch every robot drives the new layout and is HEALTHY.

Ports, MQTT and alerts are off (metrics_port:=0, control:=false, mqtt_host:=off,
alerts:=false), so this can run beside
a fleet that is already up; give it its own ROS_DOMAIN_ID too.
"""
import shutil
import time

import pytest
import rclpy
from fleet_interfaces.msg import FleetSummary, TaskStatus
from fleet_sim import factory_map as fm
from fleet_sim.layout_switch import LayoutSupervisor

ROBOTS = 3
ARGS = [f"robots:={ROBOTS}", "metrics_port:=0", "control:=false", "mqtt_host:=off",
        "alerts:=false"]
SWITCH_LIMIT_S = 30.0       # stop, restart and every robot HEALTHY again within this

pytestmark = pytest.mark.skipif(shutil.which("ros2") is None, reason="needs a sourced ROS 2")


@pytest.fixture
def node():
    rclpy.init()
    n = rclpy.create_node("layout_switch_test")
    yield n
    n.destroy_node()
    rclpy.shutdown()


def wait_until_driving(node, layout, timeout_s):
    """Spin until every robot reports a plan node of `layout` and the monitor says all
    HEALTHY. Returns (ok, what was seen)."""
    nodes = set(fm.load(layout)["nodes"])
    plans, summary = {}, []
    subs = [node.create_subscription(TaskStatus, "/fleet/task_status",
                                     lambda m: plans.__setitem__(m.robot_id, m.plan_node), 50),
            node.create_subscription(FleetSummary, "/fleet/summary", summary.append, 10)]
    try:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
            on_layout = len(plans) == ROBOTS and all(p in nodes for p in plans.values())
            healthy = summary and summary[-1].healthy == ROBOTS == summary[-1].total
            if on_layout and healthy:
                return True, plans
        last = [(r.robot_id, r.state) for r in summary[-1].robots] if summary else None
        return False, (plans, last)
    finally:
        for sub in subs:
            node.destroy_subscription(sub)


def test_switching_layouts_restarts_the_fleet_healthy(node):
    published = []
    sup = LayoutSupervisor(ARGS, fm.DEFAULT, publish=published.append, log=print)
    sup.start()
    try:
        ok, seen = wait_until_driving(node, fm.DEFAULT, 40.0)
        assert ok, seen
        for name in [n for n in fm.available() if n != fm.DEFAULT] + [fm.DEFAULT]:
            started = time.monotonic()
            sup.switch(name)
            ok, seen = wait_until_driving(node, name, SWITCH_LIMIT_S)
            took = time.monotonic() - started
            assert ok, (name, seen)
            assert took < SWITCH_LIMIT_S, f"{name}: {took:.1f} s"
            print(f"switched to {name} in {took:.1f} s")
        assert [p["state"] for p in published[-2:]] == ["switching", "running"]
    finally:
        sup.stop()
    assert sup.proc is None
