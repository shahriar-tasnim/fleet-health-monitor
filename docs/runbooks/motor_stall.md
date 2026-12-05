# Runbook: MOTOR_STALL (robot FAULTED, latched)

**Rule:** the robot commands motion (`motion_commanded: true`) but its wheel encoders do not
change for 2.0 s of received heartbeats. State: **FAULTED**. **Latched:** it stays until an
operator clears it, even after the wheels move again.
**Measured detection:** median 2.58 s, max 3.52 s over 10 trials (`results/latency.csv`).

## Symptom
From a real injection on r4 (and on r6, which was carrying a part):

    [monitor_node-1] [INFO] [1796492282.189171804] [fleet_monitor]: r4: HEALTHY -> FAULTED (MOTOR_STALL raised)
    [monitor_node-1] [INFO] [1796492492.289261585] [fleet_monitor]: r6: HEALTHY -> FAULTED (MOTOR_STALL raised)
    [dispatcher-8] [INFO] [1796492492.968708721] [fleet_dispatcher]: r6 is FAULTED: it was carrying packed order; O0058 is re-picked at PACK-1 by the next free robot

Grafana: the **Faulted** tile goes up by one, the robot's row turns red, and *Faults raised*
shows a MOTOR_STALL bar. In *Fleet control* the row says FAULTED with MOTOR_STALL. The robot
stands still, its order goes to another robot, and the others drive round it.

## Scope check: one robot or the whole fleet?
One robot is a drive problem on that robot. Several robots stalling in the same place points
at the floor (a spill, a ramp, debris) rather than the robots.

## Checks in order
1. **Publisher alive.** Yes (heartbeats arrive).
2. **Link.** Fine.
3. **Sender clock.** Not involved.
4. **The robot.** Two heartbeats a couple of seconds apart: motion commanded, encoders frozen.

       $ ros2 topic echo --once /fleet/heartbeat --filter "m.robot_id == 'r6'" | grep -E 'motion_commanded|encoder_ticks'
       motion_commanded: true
       encoder_ticks: 842632
       $ ros2 topic echo --once /fleet/heartbeat --filter "m.robot_id == 'r6'" | grep -E 'motion_commanded|encoder_ticks'
       motion_commanded: true
       encoder_ticks: 842632

   A robot that is only waiting (in a queue, at a station) reports
   `motion_commanded: false`, so waiting never counts as a stall.

## Root cause (in the demo)
`ros2 run fleet_sim inject_fault r4 MOTOR_STALL` jams the wheels: the robot keeps commanding
motion but does not move, like a blocked wheel or a dead motor driver.

## Fix
Free the robot first, then clear the latch. A clear before the robot is fixed just raises the
fault again after 2 s.

    $ ros2 run fleet_sim inject_fault r4 MOTOR_STALL off
    r4: MOTOR_STALL off

    $ ros2 service call /fleet/clear_fault fleet_interfaces/srv/ClearFault "{robot_id: r4, fault: MOTOR_STALL}"
    requester: making request: fleet_interfaces.srv.ClearFault_Request(robot_id='r4', fault='MOTOR_STALL')

    response:
    fleet_interfaces.srv.ClearFault_Response(success=True, message='MOTOR_STALL cleared on r4')

    [monitor_node-1] [INFO] [1796492298.789572194] [fleet_monitor]: r4: FAULTED -> HEALTHY (MOTOR_STALL cleared by operator)
    [dispatcher-8] [INFO] [1796492298.889847686] [fleet_dispatcher]: r4 is HEALTHY again: back in service

Or press **RESET** on the robot's row in the Grafana *Fleet control* panel, which does both.

## Verify
The row is green and stays HEALTHY for 30 s (checked in the injection session), and the
robot moves and takes orders again.

## Prevention
- Keep the lanes clear; log where stalls happen to find bad spots on the floor.
- A robot that stalls again soon after a clear needs its drive checked, not another clear.
