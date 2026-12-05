# Runbook: ESTOP (robot FAULTED, latched)

**Rule:** the robot reports `estop: true` (someone pressed its emergency stop, or the
*E-STOP* button in Grafana). State: **FAULTED**. **Latched:** it stays until an operator
clears it, and the clear is refused while the E-stop is still pressed.
**Measured detection:** median 0.42 s, max 0.54 s over 10 trials (`results/latency.csv`):
the next heartbeat carries the flag.

## Symptom
From a real injection on r5:

    [monitor_node-1] [INFO] [1796492336.788941814] [fleet_monitor]: r5: HEALTHY -> FAULTED (ESTOP raised)
    [dispatcher-8] [INFO] [1796492336.969288036] [fleet_dispatcher]: r5 is FAULTED: O0047 goes back in the queue

Grafana: the **Faulted** tile goes up by one, r5's row turns red, *Faults raised* shows an
ESTOP bar, and in *Fleet control* the E-STOP button on that row turns dark. The robot stops
at once; its order goes to another robot and the others drive round it.

## Scope check: one robot or the whole fleet?
One robot: someone pressed its button, or it hit something. Every robot at once: a site-wide
stop, so find out why before resetting anything.

## Checks in order
1. **Publisher alive.** Yes (heartbeats arrive).
2. **Link.** Fine.
3. **Sender clock.** Not involved.
4. **The robot.** It reports the E-stop itself, and stops commanding motion:

       $ ros2 topic echo --once /fleet/heartbeat --filter "m.robot_id == 'r5'"
       robot_id: r5
       ...
       motion_commanded: false
       encoder_ticks: 676730
       estop: true

   Go and look at the robot before releasing it: an E-stop is pressed for a reason.

## Root cause (in the demo)
`ros2 run fleet_sim inject_fault r5 ESTOP` (or E-STOP in Grafana) presses the robot's E-stop.

## Fix
Release the E-stop, then clear the latch. Clearing while it is still pressed is refused:

    $ ros2 service call /fleet/clear_fault fleet_interfaces/srv/ClearFault "{robot_id: r6, fault: ESTOP}" | grep Response
    fleet_interfaces.srv.ClearFault_Response(success=False, message='E-stop is still pressed on r6')

    $ ros2 run fleet_sim inject_fault r6 ESTOP off
    r6: ESTOP off

    $ ros2 service call /fleet/clear_fault fleet_interfaces/srv/ClearFault "{robot_id: r6, fault: ESTOP}" | grep Response
    fleet_interfaces.srv.ClearFault_Response(success=True, message='ESTOP cleared on r6')

A second clear answers `ESTOP is not latched on r6`: that is fine, it was already cleared.
The monitor log for r5:

    [monitor_node-1] [INFO] [1796492351.082350384] [fleet_monitor]: r5: FAULTED -> HEALTHY (ESTOP cleared by operator)
    [dispatcher-8] [INFO] [1796492351.893676873] [fleet_dispatcher]: r5 is HEALTHY again: back in service

Or press **RESET** on the robot's row in the Grafana *Fleet control* panel, which releases
and clears in one go.

## Verify
The row is green and stays HEALTHY for 30 s (checked in the injection session), and the
robot takes a new order:

    [dispatcher-8] [INFO] [1796492374.978728668] [fleet_dispatcher]: r5 picked up raw stock at RACK-B (O0053)

## Prevention
- Record who pressed the E-stop and why; repeated stops at one place point at a layout or
  traffic problem.
- Never clear an E-stop remotely without someone checking the robot on site.
