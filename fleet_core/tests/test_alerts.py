"""Alert rules: who is told what and when, escalation, acknowledging, resolving."""
import pytest
from fleet_core.alerts import CRITICAL, WARNING, AlertManager, runbook_url


@pytest.fixture
def am():
    return AlertManager(escalate_after_s=300, repeat_s=300, max_escalations=3, batch_s=60,
                        reraise_quiet_s=60, clock=lambda t: f"t{t:g}")


def test_critical_fault_alerts_at_once_with_everything_needed(am):
    [n] = am.on_event("r4", "ESTOP", "raised", now=10, zone="PACK-2", layout="factory_loop")
    assert n.kind == "alert" and n.priority == 4 and not n.urgent and n.ackable
    a = n.alert
    assert (a.robot, a.fault, a.severity, a.zone, a.layout) == \
        ("r4", "ESTOP", CRITICAL, "PACK-2", "factory_loop")
    assert n.title == "r4: emergency stop pressed"
    assert "PACK-2 / factory_loop" in n.message and "since t10" in n.message
    assert a.runbook.endswith("/docs/runbooks/estop.md") and a.runbook in n.message


def test_offline_and_stall_are_critical_too(am):
    assert am.on_event("r1", "HEARTBEAT_TIMEOUT", "raised", 0)[0].alert.severity == CRITICAL
    assert am.on_event("r2", "MOTOR_STALL", "raised", 0)[0].alert.severity == CRITICAL


def test_the_same_fault_is_one_alert_while_it_lasts(am):
    assert len(am.on_event("r4", "ESTOP", "raised", 0)) == 1
    assert am.on_event("r4", "ESTOP", "raised", 5) == []
    assert len(am.active()) == 1


def test_state_changes_and_unknown_faults_are_ignored(am):
    assert am.on_event("r1", None, "state change", 0) == []
    assert am.on_event("r1", "COSMIC_RAY", "raised", 0) == []
    assert am.on_event("r1", "ESTOP", "cleared", 0) == []        # nothing open


def test_unanswered_critical_escalates_urgently_then_repeats_up_to_the_cap(am):
    am.on_event("r4", "ESTOP", "raised", 0)
    assert am.tick(299) == []
    [n] = am.tick(300)
    assert n.kind == "escalation" and n.priority == 5 and n.urgent and n.ackable
    assert n.title.startswith("STILL UNANSWERED: r4")
    assert "reminder 1 of 3" in n.message and "5 min" in n.message
    assert am.tick(400) == []
    assert am.tick(600)[0].alert.escalations == 2
    assert am.tick(900)[0].alert.escalations == 3
    assert am.tick(1200) == [] and am.tick(5000) == []           # cap reached


def test_ack_stops_escalation(am):
    a = am.on_event("r4", "ESTOP", "raised", 0)[0].alert
    ok, msg = am.ack(a.id, now=120, by="ntfy")
    assert ok and "acknowledged r4 ESTOP" in msg
    assert am.tick(300) == [] and am.tick(10_000) == []
    assert am.unacked() == [] and am.active() == [a]             # still active until cleared
    assert a.acked_by == "ntfy" and a.as_dict()["acked"]


def test_ack_after_escalation_stops_the_repeats(am):
    a = am.on_event("r4", "ESTOP", "raised", 0)[0].alert
    am.tick(300)
    am.ack(a.id, 310)
    assert am.tick(600) == []


def test_ack_edge_cases(am):
    assert am.ack(99, 0) == (False, "no alert 99")
    a = am.on_event("r4", "ESTOP", "raised", 0)[0].alert
    am.ack(a.id, 1, by="grafana")
    assert "already acknowledged by grafana" in am.ack(a.id, 2)[1]
    am.on_event("r4", "ESTOP", "cleared by operator", 3)
    assert "already resolved" in am.ack(a.id, 4)[1]


def test_ack_robot_acks_all_of_its_alerts(am):
    am.on_event("r4", "ESTOP", "raised", 0)
    am.on_event("r4", "MOTOR_STALL", "raised", 0)
    am.on_event("r5", "ESTOP", "raised", 0)
    assert len(am.ack_robot("r4", 1)) == 2
    assert [a.robot for a in am.unacked()] == ["r5"]


def test_clearing_sends_resolved_and_ends_the_alert(am):
    a = am.on_event("r4", "ESTOP", "raised", 0, zone="PACK-2")[0].alert
    [n] = am.on_event("r4", "ESTOP", "cleared by operator", 42)
    assert n.kind == "resolved" and n.priority == 2 and not n.ackable
    assert n.title == "Resolved: r4 emergency stop pressed"
    assert "cleared by operator" in n.message and "raised t0" in n.message
    assert am.active() == [] and a.resolved_at == 42
    assert am.tick(10_000) == []                                 # no escalation after


def test_a_critical_fault_that_comes_back_alerts_again(am):
    am.on_event("r4", "ESTOP", "raised", 0)
    am.on_event("r4", "ESTOP", "cleared by operator", 10)
    [n] = am.on_event("r4", "ESTOP", "raised", 20)
    assert n.kind == "alert" and n.alert.id == 2


def test_warnings_are_batched_into_one_message_and_never_escalate(am):
    assert am.on_event("r1", "LOW_BATTERY", "raised", 0, zone="W → SW") == []
    assert am.on_event("r2", "SENSOR_FREEZE", "raised", 30) == []
    assert am.tick(59) == []
    [n] = am.tick(60)
    assert n.kind == "warnings" and n.priority == 3 and not n.ackable
    assert n.title == "2 fleet warnings"
    assert n.message.splitlines() == ["r1 battery low at W → SW since t0",
                                      "r2 sensor frozen since t30"]
    assert all(a.severity == WARNING for a in n.alerts)
    assert am.tick(10_000) == []


def test_a_single_warning_is_titled_by_robot(am):
    am.on_event("r1", "LOW_BATTERY", "raised", 0)
    assert am.tick(60)[0].title == "r1: battery low"


def test_a_warning_that_clears_before_the_batch_is_never_sent(am):
    am.on_event("r1", "LOW_BATTERY", "raised", 0)
    assert am.on_event("r1", "LOW_BATTERY", "cleared", 20) == []
    assert am.tick(60) == []


def test_a_sent_warning_gets_a_resolved_message(am):
    am.on_event("r1", "LOW_BATTERY", "raised", 0)
    am.tick(60)
    assert am.on_event("r1", "LOW_BATTERY", "cleared", 90)[0].kind == "resolved"


def test_a_flapping_warning_does_not_spam(am):
    am.on_event("r1", "LOW_BATTERY", "raised", 0)
    am.tick(60)                                                  # sent at 60
    am.on_event("r1", "LOW_BATTERY", "cleared", 70)
    assert am.on_event("r1", "LOW_BATTERY", "raised", 80) == []  # reopened quietly
    assert am.tick(200) == [] and len(am.active()) == 1
    am.on_event("r1", "LOW_BATTERY", "cleared", 300)
    am.on_event("r1", "LOW_BATTERY", "raised", 400)              # long after: a new alert
    assert am.tick(460)[0].kind == "warnings"


def test_runbook_links_follow_the_fault_name():
    assert runbook_url("HEARTBEAT_TIMEOUT", "http://x/runbooks") == \
        "http://x/runbooks/heartbeat_timeout.md"


def test_every_fault_has_a_runbook_in_the_repo():
    from pathlib import Path

    from fleet_core.alerts import SEVERITY
    runbooks = Path(__file__).resolve().parents[2] / "docs" / "runbooks"
    if not runbooks.is_dir():
        pytest.skip("repo docs/ not found")
    for fault in SEVERITY:
        assert (runbooks / f"{fault.lower()}.md").is_file(), fault


def test_short_escalation_times_read_in_seconds():
    am = AlertManager(escalate_after_s=30, repeat_s=30, max_escalations=2, batch_s=60,
                      clock=lambda t: f"t{t:g}")
    am.on_event("r1", "ESTOP", "raised", 0)
    [n] = am.tick(31)
    assert "Not acknowledged for 31 s" in n.message
