from fleet_core import demo


def test_demo_prints_the_three_faults_in_order(capsys):
    demo.main()
    out = capsys.readouterr().out
    order = [out.index("HEARTBEAT_TIMEOUT"), out.index("MOTOR_STALL"),
             out.index("LOW_BATTERY")]
    assert order == sorted(order)
    assert "'OFFLINE': 1" in out and "'FAULTED': 1" in out and "'DEGRADED': 1" in out
