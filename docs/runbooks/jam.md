# Runbook: JAM (robot DEGRADED, then FAULTED after 60 s)

**Rule:** two or more robots have been waiting for 15 s (`jam_s:=`) in a queue that ends at
this robot, and this robot has not moved for 15 s; or robots wait for each other in a circle
(a deadlock). Each waiting robot says whom it is waiting for (`blocked_by` in its heartbeat:
the robot right ahead of it, or the robot whose turn it is at a merge point), and the monitor
follows those links to the robot at the front: the JAM goes on that one. State: **DEGRADED**.
Alert: **critical** (sent at once, escalates until acknowledged).

**Recovery without an operator:** the robot is nudged when the JAM is raised and every 20 s
after (it forgets any pass it planned, drives on round the loop if it went past its stop,
gives up its merge claim, and backs off a little if there is room behind it). If the JAM is
still there after 60 s (`jam_fault_s:=`) it is **latched**: the robot goes **FAULTED** and
stands still, its order goes to another robot, and the others drive round it (on the loop) or
turn back and leave by the other end (in an aisle). An operator then has to look at it.

A broken robot (FAULTED or OFFLINE) is never the root of a JAM: it has its own alert, and the
fleet already drives round it.

## Symptom
From a real session on the factory loop: an obstacle put in front of r3 on the east side,
the robots behind it queue up.

    [robot_node-4] [WARN] [1796698337.016886835] [robot_r3]: fault injection: OBSTACLE on
    [monitor_node-1] [INFO] [1796698360.343609162] [fleet_monitor]: r3: HEALTHY -> DEGRADED (NO_PROGRESS raised) at CNC-2
    [monitor_node-1] [INFO] [1796698366.433298811] [fleet_monitor]: r3: DEGRADED -> DEGRADED (JAM raised) at CNC-2, queued behind it: r1 r2
    [robot_node-4] [WARN] [1796698366.760652411] [robot_r3]: others are stuck behind me (JAM): nudged
    [robot_node-4] [WARN] [1796698389.763017655] [robot_r3]: others are stuck behind me (JAM): nudged
    [robot_node-4] [WARN] [1796698412.768717546] [robot_r3]: others are stuck behind me (JAM): nudged
    [dispatcher-12] [INFO] [1796698426.808783001] [fleet_dispatcher]: r3 is FAULTED: it was carrying machined part; O0011 is re-picked at CNC-2 by the next free robot

Within a minute the other nine were driving round r3 and delivering again. In a later run
(narrow_aisle, r3 stuck at the mouth of aisle 4 with r6 waiting to come out of it) the
latch reads:

    [monitor_node-1] [INFO] [1796698700.464315596] [fleet_monitor]: r3: DEGRADED -> FAULTED (JAM latched: operator needed) at RECV-1 → T4, deadlock with r1 r2 r4 r5 r6 r7 r9 r10

Grafana: the robot's row turns orange (red once latched) with JAM; on the floor map every
waiting robot has a yellow ring, so the queue and its front are easy to see. *Faults by
zone* shows a JAM bar where it happened.

## Scope check: one robot or the whole fleet?
- **One JAM, a queue behind one robot:** something is stopping that robot (an obstacle, a
  person, a station it cannot reach). The robots behind it are fine.
- **"deadlock with ...":** robots wait for each other in a circle, often two robots face to
  face at a merge point or aisle mouth.
- **JAMs again and again in the same zone:** a layout problem (a merge with too much
  traffic, a station that makes robots queue across the lane).

## Checks in order
1. **Publisher alive.** Yes (heartbeats arrive, or it would be OFFLINE).
2. **Who is waiting for whom?** The log line lists the queue. Per robot:

       $ ros2 topic echo --once /fleet/heartbeat --filter "m.robot_id == 'r6'" | grep -E 'motion_commanded|route_remaining_m|blocked_by'
       motion_commanded: false
       route_remaining_m: 11.976385116577148
       blocked_by: r3

   or all at once: `curl -s localhost:8000/metrics | grep robot_blocked_s` (seconds each
   robot has been waiting right now).
3. **The robot at the front:** look at it (the 3D viewer, or the floor map). Why is it not
   moving?

## Fix
Clear what is stopping the robot at the front. Then press **RESET** on its row in *Fleet
control*: that turns every test fault off and clears the latched JAM. By hand:

    $ ros2 run fleet_sim inject_fault r3 OBSTACLE off
    $ ros2 service call /fleet/clear_fault fleet_interfaces/srv/ClearFault "{robot_id: r3, fault: JAM}"

From the factory session above:

    [monitor_node-1] [INFO] [1796698499.116779755] [fleet_monitor]: r3: FAULTED -> HEALTHY (JAM cleared by operator) at CNC-2
    [control_panel-13] [INFO] [1796698499.141550390] [fleet_control]: operator: r3: all faults off, cleared JAM
    [dispatcher-12] [INFO] [1796698499.741100812] [fleet_dispatcher]: r3 is HEALTHY again: back in service

## Verify
No yellow rings left on the floor map within a minute, `robot_blocked_s` back to 0 for
every robot, and deliveries going up again.

## Prevention
- Merge points (the dock exit, aisle mouths) are one robot at a time, first come, first
  served: robots never both claim the same gap. Add a `reserve:` node in the layout file for
  any other spot where robots keep meeting.
- Count `jam_events_total{zone}` over a shift to find the bad spots.
