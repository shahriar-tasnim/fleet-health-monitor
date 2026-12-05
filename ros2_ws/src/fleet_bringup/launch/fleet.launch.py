"""Start N MuJoCo robots and the fleet monitor with one command.

Robots see each other (via /fleet/pose) and keep their distance, so any number can share the floor.

    ros2 launch fleet_bringup fleet.launch.py                       # 3 robots doing factory jobs
    ros2 launch fleet_bringup fleet.launch.py robots:=10 jobs:=false  # just drive the loop
    ros2 launch fleet_bringup fleet.launch.py viewer:=true          # + one window with the fleet
    ros2 launch fleet_bringup fleet.launch.py robots:=5 world:=arena  # plain walled arena
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from fleet_sim.route import loop_from

# The AMR loop painted on the factory floor, counter-clockwise seen from above.
FACTORY_LOOP = [(-6.2, -2.2), (0.0, -2.2), (6.2, -2.2), (6.2, 0.0),
                (6.2, 2.2), (0.0, 2.2), (-6.2, 2.2), (-6.2, 0.0)]


def factory_route(i: int, count: int):
    """Robot i of count drives the loop. Traffic is one-way (like real AMR lanes, so
    nobody meets head-on), and the robots start evenly spaced round the loop."""
    loop = loop_from(FACTORY_LOOP, i / count)
    return [c for point in loop for c in point]          # flatten for the ROS parameter


def make_nodes(context):
    count = int(LaunchConfiguration("robots").perform(context))
    viewer = LaunchConfiguration("viewer").perform(context).lower() == "true"
    world = LaunchConfiguration("world").perform(context)
    jobs = world == "factory" and LaunchConfiguration("jobs").perform(context).lower() == "true"
    models = os.path.join(get_package_share_directory("fleet_sim"), "models")
    robot_ids = [f"r{i}" for i in range(1, count + 1)]

    nodes = [Node(
        package="fleet_monitor", executable="monitor_node", name="fleet_monitor",
        parameters=[{"expected_robots": robot_ids}],
        output="screen",
    )]
    for i, robot_id in enumerate(robot_ids):
        params = {
            "robot_id": robot_id,
            # Each robot drains at a different rate, so they don't all go low together.
            # With jobs they can recharge, so they drain more gently.
            "drain_rate": 0.7 + 0.15 * i if jobs else 1.0 + 0.5 * i,
            # Every other robot becomes a solid stand-in in this robot's world.
            "peers": count - 1,
        }
        if jobs:
            params["model"] = os.path.join(models, "factory_robot.xml")
            params.update(jobs=True, start_fraction=i / count)
        elif world == "factory":
            params["model"] = os.path.join(models, "factory_robot.xml")
            params["route"] = factory_route(i, count)
        else:
            # Plain arena: start spread around a 1.5 m circle and bounce off the walls.
            angle = 2 * math.pi * i / count
            params.update(start_x=1.5 * math.cos(angle), start_y=1.5 * math.sin(angle),
                          start_yaw=angle + math.pi / 2)
        nodes.append(Node(
            package="fleet_sim", executable="robot_node", name=f"robot_{robot_id}",
            parameters=[params],
            output="log",                        # robots are quiet; the monitor prints events
        ))
    if jobs:
        # The fleet manager: makes orders, assigns them, sends robots to charge.
        nodes.append(Node(package="fleet_sim", executable="dispatcher", name="fleet_dispatcher",
                          output="screen"))
    if LaunchConfiguration("control").perform(context).lower() == "true":
        # Operator buttons (E-stop, reset, test faults) at http://localhost:8001,
        # also shown inside the Grafana dashboard.
        nodes.append(Node(package="fleet_sim", executable="control_panel", name="fleet_control",
                          output="screen"))
    if viewer:
        # One window with the whole fleet; ring colour = health state.
        nodes.append(Node(
            package="fleet_sim", executable="fleet_viewer", name="fleet_viewer",
            parameters=[{"robots": robot_ids,
                         "world": "factory.xml" if world == "factory" else "fleet_arena.xml"}],
            output="screen",
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robots", default_value="3", description="number of robots"),
        DeclareLaunchArgument("viewer", default_value="false",
                              description="open one MuJoCo window showing the whole fleet"),
        DeclareLaunchArgument("control", default_value="true",
                              description="operator web page on http://localhost:8001"),
        DeclareLaunchArgument("jobs", default_value="true",
                              description="factory only: robots carry parts between stations"),
        DeclareLaunchArgument("world", default_value="factory",
                              description="factory (racks, conveyor, AMR loop) or arena"),
        OpaqueFunction(function=make_nodes),
    ])
