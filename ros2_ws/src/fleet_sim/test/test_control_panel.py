from types import SimpleNamespace

from fleet_sim.control_panel import describe_job, robot_rows


def job(state, destination="", cargo="", battery=80.4):
    return SimpleNamespace(state=state, destination=destination, cargo=cargo, battery_pct=battery)


def test_job_text_reads_like_a_sentence():
    assert describe_job(None) == ""
    assert describe_job(job("idle")) == "idle"
    assert describe_job(job("to_dropoff", "SHIP", "packed order")) == "carrying packed order -> SHIP"
    assert describe_job(job("charging", "PAD-2")) == "charging at PAD-2"


def test_rows_merge_health_and_jobs_in_robot_order():
    health = {"r10": SimpleNamespace(state="FAULTED", active_faults=["ESTOP"], latched_faults=["ESTOP"]),
              "r2": SimpleNamespace(state="HEALTHY", active_faults=[], latched_faults=[])}
    rows = robot_rows(health, {"r2": job("idle"), "r3": job("idle", battery=49.6)}, {"r10": {"ESTOP"}})
    assert [r["robot"] for r in rows] == ["r2", "r3", "r10"]
    assert rows[1]["state"] == "UNKNOWN" and rows[1]["battery"] == 50   # job seen, no health yet
    assert rows[2]["injected"] == ["ESTOP"] and rows[2]["job"] == "" and rows[2]["battery"] is None
