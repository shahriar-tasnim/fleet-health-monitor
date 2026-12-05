"""One simulated AMR: steps its own MuJoCo model and publishes a Heartbeat at 2 Hz.

    ros2 run fleet_sim robot_node --ros-args -p robot_id:=r1
    ros2 run fleet_sim robot_node --ros-args -p robot_id:=r1 -p viewer:=true
"""
import os
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from ament_index_python.packages import get_package_share_directory
from fleet_interfaces.msg import Heartbeat
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from fleet_sim.amr import AMRSim

PHYSICS_BATCH_S = 0.02      # 50 Hz timer, each tick runs 10 MuJoCo steps of 2 ms (500 Hz physics)
HEARTBEAT_PERIOD_S = 0.5    # 2 Hz
POSE_PERIOD_S = 0.05        # 20 Hz, smooth enough for the fleet viewer
CRUISE_RAD_S = 8.0          # wheel speed when driving straight
TURN_RAD_S = 4.0            # wheel speed when spinning in place
WALL_DISTANCE_M = 0.6       # start turning when the wall is this close
TURN_TIME_S = 1.2           # how long to spin before driving again


class RobotNode(Node):
    def __init__(self):
        super().__init__("robot_node")
        self.robot_id = self.declare_parameter("robot_id", "r1").value
        self.drain_rate = self.declare_parameter("drain_rate", 1.0).value
        use_viewer = self.declare_parameter("viewer", False).value
        model = self.declare_parameter("model", os.path.join(
            get_package_share_directory("fleet_sim"), "models", "arena.xml")).value

        self.sim = AMRSim(model)
        self.sim.set_pose(self.declare_parameter("start_x", 0.0).value,
                          self.declare_parameter("start_y", 0.0).value,
                          self.declare_parameter("start_yaw", 0.0).value)
        self.battery_pct = 100.0
        self.turn_until = 0.0
        self.viewer = None
        if use_viewer:
            import mujoco.viewer
            self.viewer = mujoco.viewer.launch_passive(self.sim.model, self.sim.data)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(Heartbeat, "/fleet/heartbeat", qos)
        self.create_timer(PHYSICS_BATCH_S, self.physics_tick)
        self.create_timer(HEARTBEAT_PERIOD_S, self.publish_heartbeat)
        # Pose is only for the fleet viewer; health logic never uses it.
        self.pose_pub = self.create_publisher(PoseStamped, "/fleet/pose", qos)
        self.create_timer(POSE_PERIOD_S, self.publish_pose)
        self.get_logger().info(f"{self.robot_id} up, model {model}")

    def drive_pattern(self):
        """Drive straight; when a wall gets close, spin in place for a moment."""
        if self.sim.time < self.turn_until:
            return -TURN_RAD_S, TURN_RAD_S
        rng = self.sim.range_m()
        if 0 < rng < WALL_DISTANCE_M:
            self.turn_until = self.sim.time + TURN_TIME_S
            return -TURN_RAD_S, TURN_RAD_S
        return CRUISE_RAD_S, CRUISE_RAD_S

    def physics_tick(self):
        left, right = self.drive_pattern()
        self.sim.drive(left, right)
        self.sim.step(PHYSICS_BATCH_S)
        # Battery: a small idle draw plus a share proportional to wheel effort (%/s).
        effort = (abs(left) + abs(right)) / (2 * CRUISE_RAD_S)
        self.battery_pct = max(0.0, self.battery_pct
                               - self.drain_rate * (0.02 + 0.08 * effort) * PHYSICS_BATCH_S)
        if self.viewer is not None:
            self.viewer.sync()

    def publish_pose(self):
        (x, y, z), (qw, qx, qy, qz) = self.sim.pose()
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.robot_id      # which robot this pose belongs to
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.w, msg.pose.orientation.x = qw, qx
        msg.pose.orientation.y, msg.pose.orientation.z = qy, qz
        self.pose_pub.publish(msg)

    def publish_heartbeat(self):
        rng = self.sim.range_m()
        msg = Heartbeat()
        msg.robot_id = self.robot_id
        msg.stamp = self.get_clock().now().to_msg()
        msg.battery_pct = float(self.battery_pct)
        # Real sensors are noisy; a value that stops changing means the sensor is stuck.
        msg.sensor_value = rng + random.gauss(0.0, 0.002) if rng > 0 else rng
        msg.motion_commanded = any(abs(c) > 1e-6 for c in self.sim.data.ctrl)
        msg.encoder_ticks = self.sim.encoder_ticks()
        msg.estop = False
        self.pub.publish(msg)


def main():
    # Ctrl-C makes rclpy shut down and spin() raise; both exceptions mean "stop cleanly".
    node = None
    try:
        rclpy.init()
        node = RobotNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None and node.viewer is not None:
            node.viewer.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
