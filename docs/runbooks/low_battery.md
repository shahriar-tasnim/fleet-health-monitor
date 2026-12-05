# Runbook: LOW_BATTERY (robot DEGRADED)

**Rule:** battery below 20 %. It clears only above 25 % (hysteresis, so a battery hovering
around 20 % does not flap). State: **DEGRADED**. Not latched.
**Measured detection:** median 0.40 s, max 0.56 s over 10 trials (`results/latency.csv`):
the next heartbeat carries the new level.

## Symptom
From a real injection on r3 (battery 69 % dropped to 14 %):

    [monitor_node-1] [INFO] [1796492223.989724716] [fleet_monitor]: r3: HEALTHY -> DEGRADED (LOW_BATTERY raised)
    [dispatcher-8] [INFO] [1796492240.012423261] [fleet_dispatcher]: r3 delivered packed order to SHIP (O0042, 20 s)
    [dispatcher-8] [INFO] [1796492240.468341775] [fleet_dispatcher]: r3 battery 14%: sent to charge at PAD-1

Grafana: the **Degraded** tile goes up by one, r3's row turns orange, its line in *Battery
per robot* drops into the red band below 20 %, and *Faults raised* shows a LOW_BATTERY bar.
The robot finishes its current order, then the dispatcher sends it to a charging pad.

## Scope check: one robot or the whole fleet?
One robot low is normal wear. Many robots low together means charging is not keeping up:
not enough pads, or pads not charging.

## Checks in order
1. **Publisher alive.** Yes (heartbeats arrive).
2. **Link.** Fine.
3. **Sender clock.** Not involved.
4. **The robot.** Read the level it reports. Before and after the injection:

       $ ros2 topic echo --once /fleet/heartbeat --filter "m.robot_id == 'r3'"
       robot_id: r3
       ...
       battery_pct: 69.07706451416016

       $ ros2 topic echo --once /fleet/heartbeat --filter "m.robot_id == 'r3'"
       robot_id: r3
       ...
       battery_pct: 14.455987930297852

   A sudden drop (69 % to 14 % in seconds) is a battery or gauge fault. A slow slide is
   normal use: check why it was not sent to charge earlier (the dispatcher charges at 50 %).

## Root cause (in the demo)
`ros2 run fleet_sim inject_fault r3 LOW_BATTERY` drops the reported battery to 15 %, like a
failing cell. Turning it off restores the real level, like a battery swap.

## Fix
Charge or swap the battery. In the demo:

    $ ros2 run fleet_sim inject_fault r3 LOW_BATTERY off
    r3: LOW_BATTERY off

    [monitor_node-1] [INFO] [1796492240.989628188] [fleet_monitor]: r3: DEGRADED -> HEALTHY (LOW_BATTERY cleared)

## Verify
The row is green and stays HEALTHY for 30 s (checked in the injection session), and the
battery line is back above 25 %.

## Prevention
- The dispatcher sends robots to charge at 50 %, well before 20 %; LOW_BATTERY firing means
  that plan failed (all pads busy, a fault, or a bad battery).
- If it fires often, the fleet needs more charging pads (the factory has three) or
  longer charging breaks.
