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
"""
KNOWN = ("HEARTBEAT_TIMEOUT", "SENSOR_FREEZE", "MOTOR_STALL", "LOW_BATTERY", "ESTOP", "OBSTACLE",
         "TELEMETRY_DROPOUT")
OBSTACLE_RANGE_M = 0.2      # what the rangefinder sees with the obstacle in front
LOW_BATTERY_PCT = 15.0


class FaultInjector:
    def __init__(self):
        self.active = set()
        self.frozen_value = None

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
        return True, f"{fault} {'on' if enable else 'off'}"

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
