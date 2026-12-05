# Runbook: SENSOR_FREEZE (robot DEGRADED)

**Rule:** the robot's `sensor_value` (its front rangefinder) is exactly the same for 5.0 s
of received heartbeats. A real sensor always has a little noise, so an identical value means
it is stuck. State: **DEGRADED**. Not latched: it clears when the value changes again.
**Measured detection:** median 5.18 s, max 5.48 s over 10 trials (`results/latency.csv`).

## Symptom
From a real injection on r2:

    [monitor_node-1] [INFO] [1796492167.198306297] [fleet_monitor]: r2: HEALTHY -> DEGRADED (SENSOR_FREEZE raised)

Grafana: the **Degraded** tile goes up by one, r2's row turns orange, and *Faults raised*
shows a SENSOR_FREEZE bar. In *Fleet control* the row says DEGRADED with SENSOR_FREEZE.
The robot keeps working: the dispatcher still gives it orders.

## Scope check: one robot or the whole fleet?
Look at the *Degraded* tile and the timeline. One orange row is a sensor on that robot.
Several robots freezing at once points at shared software (a driver update) rather than
hardware.

## Checks in order
1. **Publisher alive.** Yes: heartbeats still arrive, otherwise it would be OFFLINE.
2. **Link.** Fine for the same reason.
3. **Sender clock.** The `stamp` keeps moving, so the robot's main loop is running; only the
   sensor reading is stuck.
4. **The robot.** Read its heartbeats a couple of seconds apart. A stuck sensor repeats the
   value to the last digit:

       $ ros2 topic echo --once /fleet/heartbeat --filter "m.robot_id == 'r6'" | grep sensor_value
       sensor_value: 1.5787791738991575
       $ ros2 topic echo --once /fleet/heartbeat --filter "m.robot_id == 'r6'" | grep sensor_value
       sensor_value: 1.5787791738991575

   A healthy robot differs in the last digits every time.

## Root cause (in the demo)
`ros2 run fleet_sim inject_fault r2 SENSOR_FREEZE` makes the robot report the same range
reading forever, like a rangefinder whose driver hung.

## Fix
On a real robot: restart the sensor driver, then check the lens and cable. In the demo:

    $ ros2 run fleet_sim inject_fault r2 SENSOR_FREEZE off
    r2: SENSOR_FREEZE off

It clears by itself with the next changing reading:

    [monitor_node-1] [INFO] [1796492186.190178850] [fleet_monitor]: r2: DEGRADED -> HEALTHY (SENSOR_FREEZE cleared)

## Verify
The row is green and stays HEALTHY for 30 s (checked in the injection session).

## Prevention
- A frozen rangefinder means the robot may not see obstacles. In this demo the fleet also
  shares positions, so robots still keep their distance, but a real robot should slow down
  or stop when its sensor is DEGRADED.
- Alert if one robot freezes more than once a shift: that is hardware, not a glitch.
