# Runbook: HEARTBEAT_TIMEOUT (robot OFFLINE)

**Rule:** no heartbeat from the robot for 3.0 s, timed on the monitor's clock (when each
heartbeat was received). State: **OFFLINE**. Not latched: it clears on the next heartbeat.
**Measured detection:** median 2.76 s, max 3.14 s over 10 trials (`results/latency.csv`).

## Symptom
Monitor log (`ros2 launch fleet_bringup fleet.launch.py`), from a real injection on r1:

    [monitor_node-1] [INFO] [1796492083.896172101] [fleet_monitor]: r1: HEALTHY -> OFFLINE (HEARTBEAT_TIMEOUT raised)
    [dispatcher-8] [INFO] [1796492083.969075904] [fleet_dispatcher]: r1 is OFFLINE: O0034 goes back in the queue
    [dispatcher-8] [INFO] [1796492085.968649468] [fleet_dispatcher]: r1 lost contact

Grafana: the **Offline** tile goes up by one, r1's row in *Health state per robot* turns
grey, and *Faults raised* shows a HEARTBEAT_TIMEOUT bar. In *Fleet control* the row says
OFFLINE and the job and battery columns stop updating. The robot stops where it is, and the
others drive round it.

## Scope check: one robot or the whole fleet?
Count who is still sending. One robot missing means a robot problem; everyone missing means
the monitor, the network or the ROS domain.

    $ timeout -s INT 5 ros2 topic echo /fleet/heartbeat --field robot_id | grep -v -- --- | sort | uniq -c
          6 r1
          6 r2
          7 r3
          6 r4
          7 r5

(r6 was the silent one here.) The total rate drops by 2 Hz per silent robot: 6 robots send
12 Hz, so 5 send 10 Hz.

    $ timeout -s INT 12 ros2 topic hz /fleet/heartbeat 2>&1 | grep 'average rate' | tail -1
    average rate: 9.758

## Checks in order
1. **Publisher alive.** Is the robot's node still there? A crashed node is missing from the list.

       $ ros2 node list
       /fleet_control
       /fleet_dispatcher
       /fleet_monitor
       /robot_r1
       ...

   In the injected case `/robot_r1` is listed: the process runs but sends nothing (a dead
   radio). A missing node means the process died: check its output in the launch terminal.
2. **Link.** Same `ROS_DOMAIN_ID` on robot and monitor? Heartbeats use best-effort QoS, so a
   reliable-only subscriber would see nothing. `ros2 topic info -v /fleet/heartbeat` shows
   both ends.
3. **Sender clock.** Not a cause here: the monitor times heartbeats by when they arrive, so a
   robot with a wrong clock is still judged correctly.
4. **The robot.** Overloaded or stuck? `ros2 topic hz` with only that robot's messages
   would show gaps longer than 0.5 s before it goes silent.

## Root cause (in the demo)
`ros2 run fleet_sim inject_fault r1 HEARTBEAT_TIMEOUT` makes the robot stop safely and
stop publishing heartbeats, poses and job status, like a robot whose radio died.

## Fix
Bring the link or the process back. In the demo:

    $ ros2 run fleet_sim inject_fault r1 HEARTBEAT_TIMEOUT off
    r1: HEARTBEAT_TIMEOUT off

No operator clear is needed. The first heartbeat clears it:

    [dispatcher-8] [INFO] [1796492121.578240871] [fleet_dispatcher]: r1 reconnected
    [monitor_node-1] [INFO] [1796492121.889459360] [fleet_monitor]: r1: OFFLINE -> HEALTHY (HEARTBEAT_TIMEOUT cleared)
    [dispatcher-8] [INFO] [1796492121.897622773] [fleet_dispatcher]: r1 is HEALTHY again: back in service

## Verify
The row is green and stays HEALTHY for 30 s (checked in the injection session), and the
robot takes a new order:

    [dispatcher-8] [INFO] [1796492140.545410483] [fleet_dispatcher]: r1 picked up machined part at CNC-2 (O0037)

## Prevention
- Watch the *Offline* tile and the heartbeat rate; a robot that drops out often has a weak
  link or an overloaded computer.
- The order a silent robot was working on goes back in the queue at once (re-picked if it was
  carrying), so production does not wait for it.

## Not this fault
- FAULTED while silent: a latched MOTOR_STALL or ESTOP wins over OFFLINE. Clear it after the
  robot is back.
- A silent robot never shows SENSOR_FREEZE or MOTOR_STALL: those only judge heartbeats
  that arrived.
