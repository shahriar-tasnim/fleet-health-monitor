"""fleet_layout's supervisor logic, with a fake fleet process (no ROS, no MQTT)."""
import json
import signal

import pytest
from fleet_sim import layout_switch as ls


class FakeFleet:
    """Stands in for the `ros2 launch` process."""
    def __init__(self, cmd, exits_on_its_own=False):
        self.cmd, self.pid, self.signals = cmd, 4242, []
        self.code = None if not exits_on_its_own else 1

    def poll(self):
        return self.code

    def wait(self, timeout=None):
        self.code = 0
        return 0


@pytest.fixture
def fleet(monkeypatch):
    started, sent, published = [], [], []
    monkeypatch.setattr(ls.os, "getpgid", lambda pid: pid)
    monkeypatch.setattr(ls.os, "killpg", lambda pgid, sig: sent.append(sig))

    def start(cmd):
        started.append(FakeFleet(cmd))
        return started[-1]

    sup = ls.LayoutSupervisor(["robots:=3"], "factory_loop", start_process=start,
                              publish=published.append, log=lambda *_: None)
    return sup, started, sent, published


def test_starts_the_fleet_on_the_chosen_layout(fleet):
    sup, started, _, published = fleet
    sup.start()
    assert started[0].cmd == ["ros2", "launch", "fleet_bringup", "fleet.launch.py",
                              "robots:=3", "layout:=factory_loop"]
    assert published[-1]["state"] == "running" and published[-1]["layout"] == "factory_loop"
    assert "narrow_aisle" in published[-1]["available"]


def test_a_request_stops_the_fleet_and_starts_it_on_the_new_layout(fleet):
    sup, started, sent, published = fleet
    sup.start()
    sup.request(json.dumps({"layout": "narrow_aisle"}).encode())
    assert sup.handle_requests(timeout_s=0.1)
    assert sent == [signal.SIGINT]                 # Ctrl-C to the whole launch, it exited
    assert started[1].cmd[-1] == "layout:=narrow_aisle"
    states = [(p["state"], p["layout"]) for p in published]
    assert states == [("running", "factory_loop"), ("switching", "narrow_aisle"),
                      ("running", "narrow_aisle")]
    assert published[1]["previous"] == "factory_loop"


def test_bad_or_pointless_requests_are_ignored(fleet):
    sup, started, sent, _ = fleet
    sup.start()
    for payload in (b"not json", b'{"x": 1}', b'{"layout": "moon_base"}',
                    b'{"layout": "factory_loop"}'):
        sup.request(payload)
        assert sup.handle_requests(timeout_s=0.1)
    assert len(started) == 1 and sent == []


def test_parse_request_says_why_not():
    assert ls.parse_request(b'{"layout": "cross_dock"}', "factory_loop") == ("cross_dock", "")
    assert ls.parse_request(b'{"layout": "cross_dock"}', "cross_dock")[1] == "already on cross_dock"
    assert "unknown layout" in ls.parse_request(b'{"layout": "x"}', "factory_loop")[1]


def test_stops_watching_when_the_fleet_exits_on_its_own(fleet):
    sup, started, _, published = fleet
    sup.start()
    started[0].code = 1
    assert not sup.handle_requests(timeout_s=0.01)
    assert published[-1]["state"] == "stopped"


def test_a_bad_layout_name_fails_at_once():
    with pytest.raises(ls.fm.LayoutError):
        ls.LayoutSupervisor([], "moon_base", start_process=FakeFleet)


def test_command_line_splits_launch_args_layout_and_broker():
    launch, layout, host, port = ls.split_args(
        ["robots:=10", "layout:=cross_dock", "--mqtt-port", "1884", "viewer:=true"])
    assert layout == "cross_dock" and (host, port) == ("localhost", 1884)
    assert launch == ["robots:=10", "viewer:=true", "mqtt_host:=localhost", "mqtt_port:=1884"]
    launch, layout, *_ = ls.split_args(["mqtt_host:=off", "control:=false"])
    assert layout == "factory_loop" and launch == ["mqtt_host:=off", "control:=false",
                                                   "mqtt_port:=1883"]
