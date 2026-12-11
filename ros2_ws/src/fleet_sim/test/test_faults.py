from fleet_sim.dispatch import Dispatcher
from fleet_sim.faults import FaultInjector
from fleet_sim.tasks import TaskRunner


def test_stall_keeps_commanding_but_jams_the_wheels():
    f = FaultInjector()
    assert f.wheels(8.0, 8.0) == (8.0, 8.0, True)
    f.set("MOTOR_STALL", True)
    assert f.wheels(8.0, 8.0) == (0.0, 0.0, True)       # the monitor's stall signature
    assert f.wheels(0.0, 0.0) == (0.0, 0.0, False)      # waiting is not stalling


def test_estop_and_radio_loss_stop_the_robot():
    f = FaultInjector()
    f.set("estop", True)                                 # case does not matter
    assert f.estop and f.wheels(8.0, 8.0) == (0.0, 0.0, False)
    f.set("ESTOP", False)
    f.set("HEARTBEAT_TIMEOUT", True)
    assert f.silent and f.wheels(8.0, 8.0) == (0.0, 0.0, False)


def test_sensor_freeze_repeats_one_value_until_turned_off():
    f = FaultInjector()
    f.set("SENSOR_FREEZE", True, sensor_value=1.234)
    assert f.sensor(0.5) == f.sensor(0.9) == 1.234
    f.set("SENSOR_FREEZE", False)
    assert f.sensor(0.9) == 0.9


def test_unknown_fault_is_refused():
    ok, message = FaultInjector().set("FLAT_TYRE", True)
    assert not ok and "unknown" in message


def test_faulted_robot_loses_its_order_and_gets_no_work():
    d = Dispatcher()
    d.on_status("r1", "idle", "", False, "NE", 90.0, 0.0)
    (_, task), = d.tick(0.0)[0]
    d.on_status("r1", "to_pickup", task.task_id, False, "RACK-A", 90.0, 1.0)
    d.on_health("r1", "FAULTED")
    send, logs = d.tick(1.0)
    assert send == [("r1", send[0][1])] and send[0][1].kind == "cancel"
    assert d.orders[0].task_id == task.task_id and "back in the queue" in logs[0]
    d.on_status("r1", "idle", task.task_id, False, "RACK-A", 90.0, 2.0)
    assert d.tick(2.0)[0] == []                          # FAULTED: nothing new
    assert d.on_health("r1", "HEALTHY") == ["r1 is HEALTHY again: back in service"]
    assert len(d.tick(3.0)[0]) == 1


def test_robot_drops_a_cancelled_order_even_while_carrying():
    r = TaskRunner()
    r.assign("O1", "deliver", "raw stock", "RACK-B", "CNC-1")
    assert r.cancel("O1") and r.state == "idle"
    r.assign("O2", "deliver", "raw stock", "RACK-B", "CNC-1")
    r.state, r.carrying = "to_dropoff", True
    assert r.cancel("O2") and r.state == "idle" and not r.carrying
    r.assign("C3", "charge", "", "", "PAD-3")
    assert not r.cancel("C3") and r.state == "to_charger"      # charging is never cancelled


def test_broken_robot_carrying_a_part_has_its_order_re_picked():
    d = Dispatcher()
    d.on_status("r1", "idle", "", False, "NE", 90.0, 0.0)
    (_, task), = d.tick(0.0)[0]
    d.on_status("r1", "to_dropoff", task.task_id, True, task.pickup, 90.0, 1.0)
    d.on_health("r1", "FAULTED")
    send, logs = d.tick(1.5)
    assert send[0] == ("r1", send[0][1]) and send[0][1].kind == "cancel"
    assert "re-picked" in logs[0] and d.orders[0].task_id == task.task_id
    d.on_status("r2", "idle", "", False, "NE", 90.0, 2.0)
    send, _ = d.tick(2.0)
    assert ("r2", d.robots["r2"].task) in send and d.robots["r2"].task.task_id == task.task_id
    d.on_status("r1", "to_dropoff", task.task_id, True, "SE", 89.0, 4.0)   # missed the cancel
    send, _ = d.tick(4.0)
    assert any(rid == "r1" and t.kind == "cancel" for rid, t in send)     # so it is sent again


def test_lost_robot_carrying_a_part_is_replaced_and_told_on_return():
    d = Dispatcher()
    d.on_status("r1", "idle", "", False, "NE", 90.0, 0.0)
    (_, task), = d.tick(0.0)[0]
    d.on_status("r1", "to_dropoff", task.task_id, True, task.pickup, 90.0, 1.0)
    _, logs = d.tick(7.0)                                # silent for 6 s
    assert "lost contact" in logs[0] and "re-picked" in logs[0]
    assert "reconnected" in d.on_status("r1", "to_dropoff", task.task_id, True, "SE", 89.0, 9.0)[0]
    send, _ = d.tick(9.5)
    assert ("r1", send[0][1]) == send[0] and send[0][1].kind == "cancel"


def test_an_obstacle_stops_the_robot_without_breaking_anything():
    f = FaultInjector()
    ok, _ = f.set("OBSTACLE", True)
    assert ok and f.obstacle
    assert f.wheels(8.0, 8.0) == (8.0, 8.0, True)      # motors fine: robot_node sees it ahead
    assert not f.estop and not f.silent
    f.set("OBSTACLE", False)
    assert not f.obstacle


def test_telemetry_dropout_silences_reports_but_keeps_driving():
    f = FaultInjector()
    f.set("TELEMETRY_DROPOUT", True)
    assert f.reports_silent and not f.silent            # pose and zone claims keep flowing
    assert f.wheels(8.0, 8.0) == (8.0, 8.0, True)
    f.set("TELEMETRY_DROPOUT", False)
    assert not f.reports_silent


def test_wrong_way_turns_round_and_keeps_that_heading():
    import math
    f = FaultInjector()
    assert f.misbehave(0, 0, 0.0, 0.0, -1) is None
    f.set("WRONG_WAY", True)
    left, right = f.misbehave(0, 0, 0.0, 0.0, -1)
    assert left < 0 < right                                # spins round first
    assert f.misbehave(0, 0, math.pi, 1.0, -1) == (8.0, 8.0)  # then drives straight
    assert f.misbehave(0, 0, math.pi, 1.0, 0.2) == (0.0, 0.0)  # and stops for a robot ahead
    f.set("WRONG_WAY", False)
    assert f.misbehave(0, 0, math.pi, 2.0, -1) is None and f.wrong_heading is None


def test_yield_loop_goes_forward_and_back_equally():
    f = FaultInjector()
    f.set("YIELD_LOOP", True)
    fwd = f.misbehave(0, 0, 0, 10.0, -1)
    back = f.misbehave(0, 0, 0, 11.6, -1)
    assert fwd == (3.0, 3.0) and back == (-3.0, -3.0)
    assert f.misbehave(0, 0, 0, 13.1, 0.2) == (0.0, 0.0)   # forward phase, blocked
