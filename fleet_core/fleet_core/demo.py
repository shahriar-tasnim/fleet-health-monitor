"""3-robot demo on a scripted clock. Run with: python -m fleet_core.demo

r1 goes silent at t=10 s, r2's wheels jam at t=15 s, r3's battery drains.
No ROS, no real time: the clock is just a number we advance.
"""
from .models import Heartbeat
from .monitor import FleetMonitor

DT = 0.5           # heartbeat period, seconds (2 Hz, like the real robots will be)
END = 40.0         # how long the scenario runs


def make_heartbeat(robot_id: str, t: float) -> "Heartbeat | None":
    """What each robot would send at time t. None means it sent nothing."""
    battery = 90.0
    ticks = int(t * 100)                 # wheels turning steadily
    moving = True

    if robot_id == "r1" and t >= 10.0:
        return None                      # r1: radio dies at 10 s
    if robot_id == "r2" and t >= 15.0:
        ticks = 1500                     # r2: wheels jam at 15 s, motion still commanded
    if robot_id == "r3":
        battery = max(0.0, 40.0 - t)     # r3: drains 1 % per second from 40 %

    return Heartbeat(robot_id, stamp=t, battery_pct=battery,
                     sensor_value=round(1.0 + 0.001 * t, 6),   # changing, never frozen
                     motion_commanded=moving, encoder_ticks=ticks)


def fmt(event) -> str:
    fault = event.fault.value if event.fault else "-"
    return (f"t={event.stamp:5.1f}s  {event.robot_id}  "
            f"{event.old_state.value:>8} -> {event.new_state.value:<8}  "
            f"{fault:<17} {event.detail}")


def main() -> None:
    mon = FleetMonitor()
    for robot_id in ("r1", "r2", "r3"):
        mon.register(robot_id)

    print("time     robot  old state -> new state  fault             detail")
    t = 0.0
    while t <= END:
        for robot_id in mon.robots:
            hb = make_heartbeat(robot_id, t)
            if hb is not None:
                mon.ingest(hb, now=t)
        for event in mon.evaluate(now=t):
            print(fmt(event))
        t = round(t + DT, 6)

    print("\nFinal summary:", mon.summary())


if __name__ == "__main__":
    main()
