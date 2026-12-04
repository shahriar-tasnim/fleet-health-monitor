# Runbook: HEARTBEAT_TIMEOUT (robot OFFLINE)

## What it means
The monitor has received no heartbeat from the robot for 3.0 s or longer.
Measured on the monitor's clock (receive time), not the robot's stamp.
State becomes OFFLINE. It does not latch: it clears by itself on the next heartbeat.

## Seen in the demo
`python -m fleet_core.demo`: r1 stops sending at t=10.0 s. Its last heartbeat
arrived at t=9.5 s, so the event fires at t=12.5 s (9.5 + 3.0):

    t= 12.5s  r1   HEALTHY -> OFFLINE   HEARTBEAT_TIMEOUT raised

## Likely causes (check in this order)
1. Robot process crashed or was stopped.
2. Network / DDS discovery problem between robot and monitor.
3. Robot is overloaded and publishing late.
4. Clock or QoS mismatch (Week 2+: check topic QoS on both ends).

## Checks
- Week 1 (core only): re-run the demo; the event should fire 3.0 s after the last heartbeat.
- Week 2+ (ROS 2):
  - `ros2 node list` to check the robot node exists.
  - `ros2 topic hz /fleet/heartbeat` to check the rate is about 2 Hz.
  - `ros2 topic echo /fleet/heartbeat --field robot_id` to see which robots are sending.

## Recovery
Fix the cause and restart the robot node. No operator clear is needed:
the next heartbeat moves the robot back to HEALTHY (or to DEGRADED/FAULTED
if another fault is active).

## Not this fault
- FAULTED while silent: a latched critical fault (stall or E-stop) wins over OFFLINE.
  Clear it with clear_fault after fixing the robot.
- A silent robot never shows SENSOR_FREEZE or MOTOR_STALL: those detectors only
  judge received heartbeats.
