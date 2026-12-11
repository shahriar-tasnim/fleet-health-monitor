"""Simulated faults for one robot, switched on and off by the InjectFault service. No ROS.

Each fault breaks the robot the way the real thing would, so the monitor has to spot it
from heartbeats alone:

    HEARTBEAT_TIMEOUT  radio dies: the robot stops safely and goes silent
    SENSOR_FREEZE      the rangefinder reports the same value forever
    MOTOR_STALL        wheels jam: the robot keeps commanding motion but does not move
    LOW_BATTERY        the battery suddenly drops to 15 % (turning it off restores it)
    ESTOP              someone hits the E-stop: the robot stops and reports it
    OBSTACLE           something dropped right in front of it: it waits, nothing is broken,
                       and the robots behind it queue up (a traffic jam for the monitor)
    TELEMETRY_DROPOUT  the monitor's link fails but the robot does not: heartbeats and job
                       status stop, while it keeps driving and still shares its pose and
                       zone claims with the other robots (benchmark scenario S8)
    WRONG_WAY          it turns round and drives against the lane (a localisation or manual-
                       mode error) until it meets a robot head-on: each then waits for the
                       other, a deadlock (benchmark scenario S2)
    YIELD_LOOP         it keeps edging forward and backing off the same distance, so it is
                       always moving but never gets anywhere; given to two neighbours at
                       once, it reproduces what a livelock looks like from outside (S3)
"""
import math

from fleet_sim.route import drive_to

KNOWN = ("HEARTBEAT_TIMEOUT", "SENSOR_FREEZE", "MOTOR_STALL", "LOW_BATTERY", "ESTOP", "OBSTACLE",
         "TELEMETRY_DROPOUT", "WRONG_WAY", "YIELD_LOOP")
WRONG_WAY_AHEAD_M = 3.0     # WRONG_WAY steers for a point this far along its reversed heading
YIELD_SPEED = 3.0           # YIELD_LOOP wheel speed, the same forward and back
YIELD_PERIOD_S = 1.5        # YIELD_LOOP: this long forward, then this long back
OBSTACLE_RANGE_M = 0.2      # what the rangefinder sees with the obstacle in front
LOW_BATTERY_PCT = 15.0


class FaultInjector:
    def __init__(self):
        self.active = set()
        self.frozen_value = None
        self.wrong_heading = None   # WRONG_WAY: the heading it drives, fixed when it starts
        self.yield_start = None     # YIELD_LOOP: when the cycle started

    def set(self, fault, enable, sensor_value=0.0):
        """Turn a fault on or off. Returns (success, message)."""
        fault = fault.strip().upper()
        if fault not in KNOWN:
            return False, f"unknown fault {fault!r}; use one of {', '.join(KNOWN)}"
        if enable:
            self.active.add(fault)
            if fault == "SENSOR_FREEZE":
                self.frozen_value = sensor_value
        else:
            self.active.discard(fault)
        if fault == "WRONG_WAY":
            self.wrong_heading = None
        if fault == "YIELD_LOOP":
            self.yield_start = None
        return True, f"{fault} {'on' if enable else 'off'}"

    def misbehave(self, x, y, yaw, now, range_m):
        """Wheel speeds that replace the robot's own plan while WRONG_WAY or YIELD_LOOP is
        on, or None to follow the plan. Both still stop for anything right ahead."""
        if "WRONG_WAY" in self.active:
            if self.wrong_heading is None:
                self.wrong_heading = yaw + math.pi
            h = self.wrong_heading
            return drive_to(x, y, yaw, x + WRONG_WAY_AHEAD_M * math.cos(h),
                            y + WRONG_WAY_AHEAD_M * math.sin(h), range_m)
        if "YIELD_LOOP" in self.active:
            if self.yield_start is None:
                self.yield_start = now
            if int((now - self.yield_start) / YIELD_PERIOD_S) % 2:
                return -YIELD_SPEED, -YIELD_SPEED              # give way
            if 0 < range_m < 0.35:
                return 0.0, 0.0
            return YIELD_SPEED, YIELD_SPEED                    # try again
        return None

    @property
    def silent(self):
        """Publish nothing: no heartbeat, pose or job status."""
        return "HEARTBEAT_TIMEOUT" in self.active

    @property
    def reports_silent(self):
        """Send no heartbeat or job status (radio dead, or only the monitor's link down)."""
        return self.silent or "TELEMETRY_DROPOUT" in self.active

    @property
    def obstacle(self):
        return "OBSTACLE" in self.active

    @property
    def estop(self):
        return "ESTOP" in self.active

    def wheels(self, left, right):
        """What reaches the motors, given what the robot wants: (left, right, commanded).

        commanded is what the heartbeat reports as motion_commanded.
        """
        if self.estop or self.silent:              # stopped on purpose: nothing commanded
            return 0.0, 0.0, False
        commanded = abs(left) > 1e-6 or abs(right) > 1e-6
        if "MOTOR_STALL" in self.active:           # wants to move, wheels jammed
            return 0.0, 0.0, commanded
        return left, right, commanded

    def sensor(self, value):
        """The rangefinder value to report."""
        return self.frozen_value if "SENSOR_FREEZE" in self.active else value
