"""Fleet monitor node: a thin ROS 2 wrapper around fleet_core.FleetMonitor.

    ros2 run fleet_monitor monitor_node
    ros2 service call /fleet/clear_fault fleet_interfaces/srv/ClearFault "{robot_id: r2, fault: MOTOR_STALL}"

Telemetry: Prometheus metrics on http://localhost:8000/metrics and MQTT on fleet/# (see
telemetry.py). Turn them off with -p metrics_port:=0 or -p mqtt_host:="".
"""
import rclpy
from fleet_interfaces.msg import FleetSummary, HealthEvent, Heartbeat
from fleet_interfaces.srv import ClearFault
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from fleet_core import FaultType, FleetMonitor
from fleet_monitor import telemetry
from fleet_monitor.convert import event_to_msg, heartbeat_from_msg, summary_to_msg

try:                                    # the warehouse floor plan, for "where did it break"
    from fleet_sim import factory_map
except ImportError:                     # monitor installed without the simulator
    factory_map = None
NO_ZONE = "UNKNOWN"


class MonitorNode(Node):
    def __init__(self):
        super().__init__("fleet_monitor")
        self.monitor = FleetMonitor(
            timeout_s=self.declare_parameter("timeout_s", 3.0).value,
            freeze_s=self.declare_parameter("freeze_s", 5.0).value,
            stall_s=self.declare_parameter("stall_s", 2.0).value,
            low_battery_pct=self.declare_parameter("low_battery_pct", 20.0).value,
            battery_clear_pct=self.declare_parameter("battery_clear_pct", 25.0).value,
            no_progress_s=self.declare_parameter("no_progress_s", 20.0).value,
            jam_s=self.declare_parameter("jam_s", 15.0).value,
            jam_queue=self.declare_parameter("jam_queue", 2).value,
            jam_fault_s=self.declare_parameter("jam_fault_s", 60.0).value,
        )
        for robot_id in self.declare_parameter("expected_robots", [""]).value:
            if robot_id:
                self.monitor.register(robot_id)    # shows as UNKNOWN until it speaks

        hb_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        event_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Heartbeat, "/fleet/heartbeat", self.on_heartbeat, hb_qos)
        # Robots publish their pose at 20 Hz; keep the latest, export it at 2 Hz.
        self.poses = {}                                  # robot_id -> (x, y, yaw)
        self.create_subscription(PoseStamped, "/fleet/pose", self.on_pose, hb_qos)
        self.create_timer(0.5, self.export_poses)        # 2 Hz
        self.summary_pub = self.create_publisher(FleetSummary, "/fleet/summary", 10)
        self.event_pub = self.create_publisher(HealthEvent, "/fleet/events", event_qos)
        self.create_service(ClearFault, "/fleet/clear_fault", self.on_clear_fault)
        self.create_timer(0.1, self.evaluate)            # 10 Hz
        self.create_timer(1.0, self.publish_summary)     # 1 Hz
        # layout: the warehouse floor plan the fleet runs on, for fault zones and the floor map.
        # Empty = no zones (e.g. the plain arena).
        self.layout, self.plan = self.declare_parameter("layout", "").value, None
        if self.layout and factory_map is not None:
            factory_map.use(self.layout)
            self.plan = factory_map.layout()
        self.metrics = self.start_metrics(self.declare_parameter("metrics_port", 8000).value)
        self.mqtt = self.start_mqtt(self.declare_parameter("mqtt_host", "localhost").value,
                                    self.declare_parameter("mqtt_port", 1883).value)
        self.get_logger().info(f"fleet monitor up, layout {self.layout or '-'}")

    def start_metrics(self, port):
        if not port:
            return None
        try:
            zones = factory_map.zones(self.plan) if self.plan else [NO_ZONE]
            exporter = telemetry.MetricsExporter(port, zones=zones, layout=self.layout)
        except (ImportError, OSError) as e:          # library missing or port taken
            self.get_logger().warning(f"Prometheus metrics off: {e}")
            return None
        self.get_logger().info(f"Prometheus metrics on http://localhost:{port}/metrics")
        return exporter

    def start_mqtt(self, host, port):
        if not host:
            return None
        try:
            publisher = telemetry.MqttPublisher(host, port)
        except (ImportError, OSError) as e:
            self.get_logger().warning(f"MQTT off: {e}")
            return None
        self.get_logger().info(f"MQTT publishing to {host}:{port} on fleet/#")
        return publisher

    def now(self) -> float:
        """Node clock in seconds. All fleet_core times come from here (receive time)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_heartbeat(self, msg: Heartbeat):
        self.monitor.ingest(heartbeat_from_msg(msg), now=self.now())

    def on_pose(self, msg: PoseStamped):
        robot, x, y, yaw = telemetry.pose_from_msg(msg)
        if robot:
            self.poses[robot] = (x, y, yaw)

    def export_poses(self):
        if self.metrics is not None and self.poses:
            self.metrics.update_poses(self.poses)

    def zone(self, robot_id):
        """The zone the robot was last seen in (its last pose), or UNKNOWN."""
        pose = self.poses.get(robot_id)
        if pose is None or self.plan is None:
            return NO_ZONE
        return factory_map.zone(pose[0], pose[1], self.plan)

    def evaluate(self):
        for event in self.monitor.evaluate(now=self.now()):
            self.publish_event(event)

    def publish_event(self, event):
        fault = event.fault.value if event.fault else "-"
        zone = self.zone(event.robot_id)
        jam = self.monitor.jams.get(event.robot_id)
        queued = ""
        if event.fault is not None and event.fault.value == "JAM" and jam is not None:
            queued = (", deadlock with " if jam.deadlock else ", queued behind it: ") \
                + " ".join(jam.queued)
        self.get_logger().info(f"{event.robot_id}: {event.old_state.value} -> "
                               f"{event.new_state.value} ({fault} {event.detail}) at {zone}"
                               f"{queued}")
        self.event_pub.publish(event_to_msg(event, zone))
        if self.metrics is not None:
            self.metrics.count_event(event, zone)
        if self.mqtt is not None:
            self.mqtt.publish(*telemetry.event_message(event, self.now(), zone))

    def publish_summary(self):
        self.summary_pub.publish(summary_to_msg(self.monitor, self.now()))
        if self.metrics is None and self.mqtt is None:
            return
        rows = telemetry.fleet_rows(self.monitor)
        if self.metrics is not None:
            self.metrics.update(rows)
        if self.mqtt is not None:
            for row in rows:
                self.mqtt.publish(*telemetry.state_message(row, self.now()), retain=True)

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
    except RuntimeError:
        if rclpy.ok():
            raise
        # Ctrl-C landed inside rclpy's wait or take: shutting down, not a crash.
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
