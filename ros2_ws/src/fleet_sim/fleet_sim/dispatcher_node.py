"""Fleet dispatcher: makes transport orders, assigns them to robots, sends robots to charge.

    ros2 run fleet_sim dispatcher

Listens to /fleet/task_status, sends jobs on /fleet/task, and prints what the fleet is
doing. It never touches health: the monitor watches the robots on its own.
"""
import rclpy
from fleet_interfaces.msg import Task, TaskStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from fleet_sim.dispatch import Dispatcher

SUMMARY_PERIOD_S = 30.0


class DispatcherNode(Node):
    def __init__(self):
        super().__init__("fleet_dispatcher")
        self.dispatcher = Dispatcher(
            seed=self.declare_parameter("seed", 1).value,
            charge_below=self.declare_parameter("charge_below_pct", 50.0).value)
        self.pub = self.create_publisher(Task, "/fleet/task", 20)
        self.create_subscription(TaskStatus, "/fleet/task_status", self.on_status, 50)
        self.create_timer(0.5, self.tick)
        self.create_timer(SUMMARY_PERIOD_S, self.summary)
        self.started = self.now()
        self.get_logger().info("dispatcher up, waiting for robots")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_status(self, msg: TaskStatus):
        for line in self.dispatcher.on_status(msg.robot_id, msg.state, msg.task_id, msg.carrying,
                                              msg.plan_node, msg.battery_pct, self.now()):
            self.get_logger().info(line)

    def tick(self):
        send, logs = self.dispatcher.tick(self.now())
        for line in logs:
            self.get_logger().info(line)
        for robot_id, t in send:
            msg = Task()
            msg.robot_id, msg.task_id, msg.kind = robot_id, t.task_id, t.kind
            msg.cargo, msg.pickup, msg.dropoff = t.cargo, t.pickup, t.dropoff
            self.pub.publish(msg)

    def summary(self):
        self.get_logger().info(self.dispatcher.summary(self.now(), self.started))


def main():
    try:
        rclpy.init()
        rclpy.spin(DispatcherNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
