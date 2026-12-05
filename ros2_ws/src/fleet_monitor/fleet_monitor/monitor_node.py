"""Fleet monitor node: a thin ROS 2 wrapper around fleet_core.FleetMonitor.

    ros2 run fleet_monitor monitor_node
    ros2 service call /fleet/clear_fault fleet_interfaces/srv/ClearFault "{robot_id: r2, fault: MOTOR_STALL}"
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from fleet_core import FaultType, FleetMonitor
from fleet_interfaces.msg import FleetSummary, HealthEvent, Heartbeat
from fleet_interfaces.srv import ClearFault
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from fleet_monitor.convert import event_to_msg, heartbeat_from_msg, summary_to_msg


class MonitorNode(Node):
    def __init__(self):
        super().__init__("fleet_monitor")
        self.monitor = FleetMonitor(
            timeout_s=self.declare_parameter("timeout_s", 3.0).value,
            freeze_s=self.declare_parameter("freeze_s", 5.0).value,
            stall_s=self.declare_parameter("stall_s", 2.0).value,
            low_battery_pct=self.declare_parameter("low_battery_pct", 20.0).value,
            battery_clear_pct=self.declare_parameter("battery_clear_pct", 25.0).value,
        )
        for robot_id in self.declare_parameter("expected_robots", [""]).value:
            if robot_id:
                self.monitor.register(robot_id)    # shows as UNKNOWN until it speaks

        hb_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        event_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Heartbeat, "/fleet/heartbeat", self.on_heartbeat, hb_qos)
        self.summary_pub = self.create_publisher(FleetSummary, "/fleet/summary", 10)
        self.event_pub = self.create_publisher(HealthEvent, "/fleet/events", event_qos)
        self.create_service(ClearFault, "/fleet/clear_fault", self.on_clear_fault)
        self.create_timer(0.1, self.evaluate)            # 10 Hz
        self.create_timer(1.0, self.publish_summary)     # 1 Hz
        self.get_logger().info("fleet monitor up")

    def now(self) -> float:
        """Node clock in seconds. All fleet_core times come from here (receive time)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_heartbeat(self, msg: Heartbeat):
        self.monitor.ingest(heartbeat_from_msg(msg), now=self.now())

    def evaluate(self):
        for event in self.monitor.evaluate(now=self.now()):
            self.publish_event(event)

    def publish_event(self, event):
        fault = event.fault.value if event.fault else "-"
        self.get_logger().info(f"{event.robot_id}: {event.old_state.value} -> "
                               f"{event.new_state.value} ({fault} {event.detail})")
        self.event_pub.publish(event_to_msg(event))

    def publish_summary(self):
        self.summary_pub.publish(summary_to_msg(self.monitor, self.now()))

    def on_clear_fault(self, request, response):
        try:
            fault = FaultType(request.fault)
        except ValueError:
            response.success, response.message = False, f"unknown fault {request.fault!r}"
            return response
        before = len(self.monitor.events)
        response.success, response.message = self.monitor.clear_fault(
            request.robot_id, fault, now=self.now())
        for event in self.monitor.events[before:]:
            self.publish_event(event)
        return response


def main():
    # Ctrl-C makes rclpy shut down and spin() raise; both exceptions mean "stop cleanly".
    try:
        rclpy.init()
        rclpy.spin(MonitorNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
