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


def test_robot_drops_a_cancelled_order_but_keeps_what_it_carries():
    r = TaskRunner()
    r.assign("O1", "deliver", "raw stock", "RACK-B", "CNC-1")
    assert r.cancel("O1") and r.state == "idle"
    r.assign("O2", "deliver", "raw stock", "RACK-B", "CNC-1")
    r.state, r.carrying = "to_dropoff", True
    assert not r.cancel("O2") and r.state == "to_dropoff"


def test_lost_robot_carrying_a_part_can_come_back_and_finish():
    d = Dispatcher()
    d.on_status("r1", "idle", "", False, "NE", 90.0, 0.0)
    (_, task), = d.tick(0.0)[0]
    d.on_status("r1", "to_dropoff", task.task_id, True, task.pickup, 90.0, 1.0)
    _, logs = d.tick(7.0)                                # silent for 6 s
    assert "on hold" in logs[0]
    assert "reconnected" in d.on_status("r1", "to_dropoff", task.task_id, True, "SE", 89.0, 9.0)[0]
    d.on_status("r1", "idle", task.task_id, False, task.dropoff, 88.0, 20.0)
    assert d.delivered == 1
