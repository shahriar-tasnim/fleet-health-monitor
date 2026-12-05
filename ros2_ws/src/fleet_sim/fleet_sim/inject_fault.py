"""Switch a simulated fault on or off on one robot, to test the monitor.

    ros2 run fleet_sim inject_fault r3 MOTOR_STALL        # on
    ros2 run fleet_sim inject_fault r3 MOTOR_STALL off    # off

Faults: HEARTBEAT_TIMEOUT, SENSOR_FREEZE, MOTOR_STALL, LOW_BATTERY, ESTOP.
MOTOR_STALL and ESTOP latch in the monitor: after turning them off, clear them with
    ros2 service call /fleet/clear_fault fleet_interfaces/srv/ClearFault "{robot_id: r3, fault: MOTOR_STALL}"
"""
import sys

import rclpy
from fleet_interfaces.srv import InjectFault

from fleet_sim.faults import KNOWN


def main():
    args = sys.argv[1:]
    args = args[:args.index("--ros-args")] if "--ros-args" in args else args
    if len(args) not in (2, 3) or (len(args) == 3 and args[2] not in ("on", "off")):
        print(__doc__)
        return 2
    robot_id, fault = args[0], args[1].upper()
    if fault not in KNOWN:
        print(f"unknown fault {fault}; use one of {', '.join(KNOWN)}")
        return 2
    rclpy.init()
    node = rclpy.create_node("inject_fault")
    try:
        client = node.create_client(InjectFault, f"/{robot_id}/inject_fault")
        if not client.wait_for_service(timeout_sec=5.0):
            print(f"{robot_id} is not answering: is the fleet running?")
            return 1
        request = InjectFault.Request(fault=fault, enable=len(args) == 2 or args[2] == "on")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        result = future.result()
        if result is None:
            print("no reply")
            return 1
        print(f"{robot_id}: {result.message}")
        return 0 if result.success else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
