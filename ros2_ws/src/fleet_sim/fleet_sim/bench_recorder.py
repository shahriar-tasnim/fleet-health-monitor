"""Record a benchmark run: the telemetry a monitor may see, and the ground truth it may not.

    ros2 run fleet_sim bench_recorder --ros-args -p out_dir:=bench_runs/run01

Writes three JSON-lines files into out_dir (created if missing):

    telemetry.jsonl   VDA 5050-shaped state records, one per heartbeat (fleet_bench.vda).
                      The only input a monitor under test gets.
    privileged.jsonl  per heartbeat: blocked_by, drive left, E-stop and pose. For the
                      labeller only (fleet_bench.labels); never give it to a monitor.
    events.jsonl      the existing monitor's /fleet/events, so V2 can be scored as a baseline.

Times are this node's clock in seconds, the same clock bench_injector uses.
"""
import math
import os

import rclpy
from fleet_bench.vda import JsonlWriter, TelemetryTap, privileged_record
from fleet_interfaces.msg import HealthEvent, Heartbeat, TaskStatus
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class BenchRecorder(Node):
    def __init__(self):
        super().__init__("bench_recorder")
        out = self.declare_parameter("out_dir", "bench_runs/run").value
        os.makedirs(out, exist_ok=True)
        self.telemetry = JsonlWriter(os.path.join(out, "telemetry.jsonl"))
        self.privileged = JsonlWriter(os.path.join(out, "privileged.jsonl"))
        self.events = JsonlWriter(os.path.join(out, "events.jsonl"))
        self.tap = TelemetryTap()
        self.xy = {}
        sensor_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        event_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, "/fleet/pose", self.on_pose, sensor_qos)
        self.create_subscription(Heartbeat, "/fleet/heartbeat", self.on_heartbeat, sensor_qos)
        self.create_subscription(TaskStatus, "/fleet/task_status", self.on_status, 50)
        self.create_subscription(HealthEvent, "/fleet/events", self.on_event, event_qos)
        self.get_logger().info(f"recording benchmark run into {out}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg: PoseStamped):
        p = msg.pose.position
        self.xy[msg.header.frame_id] = (p.x, p.y)
        self.tap.on_pose(msg.header.frame_id, self.now(), p.x, p.y, yaw_of(msg.pose.orientation))

    def on_status(self, msg: TaskStatus):
        # A robot with no job still drives round the loop. A VDA 5050 vehicle only moves on
        # an order, so that drive is reported as one too.
        order = "roam" if msg.state == "idle" and msg.nodes else msg.task_id
        self.tap.on_status(msg.robot_id, order, msg.last_node, msg.nodes,
                           msg.state == "charging")

    def on_heartbeat(self, msg: Heartbeat):
        t = self.now()
        rec = self.tap.on_heartbeat(msg.robot_id, t, msg.battery_pct, msg.estop)
        if rec is not None:
            self.telemetry.write(rec)
        x, y = self.xy.get(msg.robot_id, (None, None))
        self.privileged.write(privileged_record(msg.robot_id, t, msg.blocked_by,
                                                msg.route_remaining_m, msg.estop, x, y))

    def on_event(self, msg: HealthEvent):
        self.events.write({"robot": msg.robot_id, "old_state": msg.old_state,
                           "new_state": msg.new_state, "fault": msg.fault or None,
                           "detail": msg.detail, "zone": msg.zone, "stamp": round(self.now(), 3)})

    def close(self):
        for w in (self.telemetry, self.privileged, self.events):
            w.close()


def main():
    node = None
    try:
        rclpy.init()
        node = BenchRecorder()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
