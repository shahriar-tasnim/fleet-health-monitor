# Runbook: NO_PROGRESS (robot DEGRADED)

**Rule:** the robot has somewhere to go (driving to a pickup, a drop-off, a charging pad or
out of the dock) and the drive left to get there (`route_remaining_m` in its heartbeat) has
not shrunk by 0.3 m for 20 s of received heartbeats (`no_progress_s:=`). State: **DEGRADED**.
Not latched: it clears as soon as the robot gets 0.3 m closer, or starts a new leg.
A robot that is loading, unloading, charging or idle reports `-1` (nowhere to go) and is never
checked; an E-stopped or FAULTED robot is not reported again.

This is the check that would have caught the PACK-2 bug (r8 sat facing the wrong way on the
one-way lane, with no motor command, so the stall detector never saw it).

## Symptom
From a real session (an obstacle put in front of r3 on the east side of the factory loop;
the robots behind it queue up):

    [robot_node-4] [WARN] [1796698337.016886835] [robot_r3]: fault injection: OBSTACLE on
    [monitor_node-1] [INFO] [1796698360.343609162] [fleet_monitor]: r3: HEALTHY -> DEGRADED (NO_PROGRESS raised) at CNC-2
    [monitor_node-1] [INFO] [1796698364.826754530] [fleet_monitor]: r2: HEALTHY -> DEGRADED (NO_PROGRESS raised) at SE → CNC-2
    [monitor_node-1] [INFO] [1796698368.925283732] [fleet_monitor]: r1: HEALTHY -> DEGRADED (NO_PROGRESS raised) at SE → CNC-2

Grafana: the robot's row turns orange with NO_PROGRESS; on the floor map its dot is orange,
and if it is waiting for another robot it has a yellow ring. The alerts send one batched
warning (never escalated).

## Scope check: one robot or the whole fleet?
- **One robot, nobody around it:** that robot (its route, an obstacle in front of it, or a
  station it cannot reach).
- **Several robots in a row, each NO_PROGRESS:** a queue. Look for a **JAM** on the robot at
  the front ([jam.md](jam.md)); fix that one and the rest follow.
- **Robots at an aisle mouth or the dock exit:** waiting for their turn at a merge point.
  A wait of 20 s or more there means heavy traffic at that point.

## Checks in order
1. **Publisher alive.** Yes (heartbeats arrive, or it would be OFFLINE).
2. **Where is it going, and is it getting closer?**

       $ ros2 topic echo --once /fleet/heartbeat --filter "m.robot_id == 'r6'" | grep -E 'motion_commanded|route_remaining_m|blocked_by'
       motion_commanded: false
       route_remaining_m: 11.976385116577148
       blocked_by: r3

   (r6, queued behind r3 in a narrow_aisle session.) If `route_remaining_m` is the same a
   few seconds later, it is stuck. `blocked_by` names the robot it is waiting for; empty with
   `motion_commanded: false` means it is waiting for something that is not a robot.
3. **Its job:** `ros2 topic echo --once /fleet/task_status --filter "m.robot_id == 'r3'"`
   shows where it is heading (`destination`).

## Fix
Clear whatever is in its way. In the demo: press **RESET** on the robot's row in *Fleet
control* (turns the obstacle off), or

    $ ros2 run fleet_sim inject_fault r3 OBSTACLE off

If others are queued behind it, the monitor raises a JAM on it after 15 s, nudges it, and
after 60 s takes it out of service so the others drive round it ([jam.md](jam.md)).

## Verify
`route_remaining_m` goes down again and the row turns green within a second of it moving.

## Prevention
Repeated NO_PROGRESS in the same zone points at a layout problem: a merge point with too
much traffic, or a station placed where robots queue across the lane.
