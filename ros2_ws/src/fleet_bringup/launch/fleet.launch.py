"""Start N MuJoCo robots and the fleet monitor with one command.

    ros2 launch fleet_bringup fleet.launch.py                 # 3 robots
    ros2 launch fleet_bringup fleet.launch.py robots:=5 viewer:=true
"""
import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_nodes(context):
    count = int(LaunchConfiguration("robots").perform(context))
    viewer = LaunchConfiguration("viewer").perform(context).lower() == "true"
    robot_ids = [f"r{i}" for i in range(1, count + 1)]

    nodes = [Node(
        package="fleet_monitor", executable="monitor_node", name="fleet_monitor",
        parameters=[{"expected_robots": robot_ids}],
        output="screen",
    )]
    for i, robot_id in enumerate(robot_ids):
        # Start the robots spread around a 1.5 m circle, each facing along it.
        angle = 2 * math.pi * i / count
        nodes.append(Node(
            package="fleet_sim", executable="robot_node", name=f"robot_{robot_id}",
            parameters=[{
                "robot_id": robot_id,
                # Each robot drains at a different rate, so they don't all go low together.
                "drain_rate": 1.0 + 0.5 * i,
                "start_x": 1.5 * math.cos(angle),
                "start_y": 1.5 * math.sin(angle),
                "start_yaw": angle + math.pi / 2,
            }],
            output="log",                        # robots are quiet; the monitor prints events
        ))
    if viewer:
        # One window with the whole fleet; ring colour = health state.
        nodes.append(Node(
            package="fleet_sim", executable="fleet_viewer", name="fleet_viewer",
            parameters=[{"robots": robot_ids}],
            output="screen",
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robots", default_value="3", description="number of robots"),
        DeclareLaunchArgument("viewer", default_value="false",
                              description="open one MuJoCo window showing the whole fleet"),
        OpaqueFunction(function=make_nodes),
    ])
