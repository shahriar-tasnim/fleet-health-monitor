"""Start N MuJoCo robots and the fleet monitor with one command.

Robots see each other (via /fleet/pose) and keep their distance, so any number can share the floor.

    ros2 launch fleet_bringup fleet.launch.py                       # 3 robots doing factory jobs
    ros2 launch fleet_bringup fleet.launch.py robots:=10 jobs:=false  # just drive the loop
    ros2 launch fleet_bringup fleet.launch.py viewer:=true          # + one window with the fleet
    ros2 launch fleet_bringup fleet.launch.py robots:=5 world:=arena  # plain walled arena
    ros2 launch fleet_bringup fleet.launch.py robots:=10 layout:=narrow_aisle   # another warehouse
    ros2 launch fleet_bringup fleet.launch.py robots:=10 traffic:=priority   # no merge zones

Layouts are fleet_sim/layouts/<name>.yaml (factory_loop, narrow_aisle, cross_dock). To switch
layout while running (from the control panel or Grafana), start the fleet with
`ros2 run fleet_sim fleet_layout robots:=10` instead: it runs this launch file and restarts it
on the new layout when asked.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from fleet_sim import factory_map as fm
from fleet_sim.route import loop_from
from fleet_sim.scene import write_scene
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Generated scenes (for layouts without a hand-made one) are written here.
SCENE_DIR = os.path.join(os.path.expanduser("~"), ".cache", "fleet_sim", "scenes")


def loop_route(i: int, count: int):
    """Robot i of count drives the layout's loop. Traffic is one-way (like real AMR lanes,
    so nobody meets head-on), and the robots start evenly spaced round the loop."""
    loop = loop_from([point for _, point in fm.LANE], i / count)
    return [c for point in loop for c in point]          # flatten for the ROS parameter


def off_to_empty(value):
    """Launch arguments cannot be empty: "off" stands for "none"."""
    return "" if value.lower() in ("", "off") else value


def make_nodes(context):
    count = int(LaunchConfiguration("robots").perform(context))
    viewer = LaunchConfiguration("viewer").perform(context).lower() == "true"
    world = LaunchConfiguration("world").perform(context)
    jobs = world == "factory" and LaunchConfiguration("jobs").perform(context).lower() == "true"
    layout = LaunchConfiguration("layout").perform(context)
    models = os.path.join(get_package_share_directory("fleet_sim"), "models")
    robot_ids = [f"r{i}" for i in range(1, count + 1)]
    seed = int(LaunchConfiguration("seed").perform(context))
    start_offset = float(LaunchConfiguration("start_offset").perform(context))
    mqtt_host = LaunchConfiguration("mqtt_host").perform(context)
    mqtt = {"mqtt_host": off_to_empty(mqtt_host),
            "mqtt_port": int(LaunchConfiguration("mqtt_port").perform(context))}
    if world == "factory":
        fm.use(layout)                                   # checks the layout file, too
        world_xml, robot_xml = write_scene(layout, models, SCENE_DIR)
    else:
        world_xml, robot_xml = os.path.join(models, "fleet_arena.xml"), None

    nodes = [Node(
        package="fleet_monitor", executable="monitor_node", name="fleet_monitor",
        parameters=[{"expected_robots": robot_ids, "layout": layout if world == "factory" else "",
                     "metrics_port": int(LaunchConfiguration("metrics_port").perform(context)),
                     "no_progress_s": float(LaunchConfiguration("no_progress_s").perform(context)),
                     "jam_s": float(LaunchConfiguration("jam_s").perform(context)),
                     "jam_fault_s": float(LaunchConfiguration("jam_fault_s").perform(context)),
                     **mqtt}],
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
            # Merge-point rules: reserved zones, or loop traffic first (see robot_node).
            "traffic": LaunchConfiguration("traffic").perform(context),
        }
        if jobs:
            params.update(model=robot_xml, layout=layout, jobs=True,
                          start_fraction=i / count + start_offset)
        elif world == "factory":
            params.update(model=robot_xml, layout=layout, route=loop_route(i, count))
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
                          parameters=[{"layout": layout, "seed": seed}], output="screen"))
    alerts_port = int(LaunchConfiguration("alerts_port").perform(context))
    if LaunchConfiguration("alerts").perform(context).lower() == "true":
        # Alerts to ntfy, the desktop and Grafana, with escalation (no account needed).
        nodes.append(Node(
            package="fleet_monitor", executable="fleet_alerts", name="fleet_alerts",
            parameters=[{"layout": layout if world == "factory" else "",
                         "port": alerts_port,
                         "ntfy_url": off_to_empty(LaunchConfiguration("ntfy_url")
                                                  .perform(context)),
                         "ntfy_topic": LaunchConfiguration("ntfy_topic").perform(context),
                         "ntfy_public_topic": off_to_empty(
                             LaunchConfiguration("ntfy_public_topic").perform(context)),
                         "desktop": LaunchConfiguration("desktop_alerts").perform(context)
                         .lower() == "true",
                         "escalate_after_s": float(LaunchConfiguration("escalate_after_s")
                                                   .perform(context))}],
            output="screen"))
    if LaunchConfiguration("control").perform(context).lower() == "true":
        # Operator buttons (E-stop, reset, test faults) at http://localhost:8001,
        # also shown inside the Grafana dashboard.
        nodes.append(Node(package="fleet_sim", executable="control_panel", name="fleet_control",
                          parameters=[{"layout": layout if world == "factory" else "",
                                       "port": int(LaunchConfiguration("control_port")
                                                   .perform(context)),
                                       "alerts_url": f"http://localhost:{alerts_port}", **mqtt}],
                          output="screen"))
    if viewer:
        # One window with the whole fleet; ring colour = health state.
        nodes.append(Node(
            package="fleet_sim", executable="fleet_viewer", name="fleet_viewer",
            parameters=[{"robots": robot_ids, "world": world_xml}],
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
                              description="factory (a warehouse layout, see layout) or arena"),
        DeclareLaunchArgument("layout", default_value=fm.DEFAULT,
                              description="warehouse layout: " + ", ".join(fm.available())),
        DeclareLaunchArgument("traffic", default_value="zones",
                              description="merge-point rules: zones (reserved, first come "
                                          "first served) or priority (loop traffic first)"),
        DeclareLaunchArgument("seed", default_value="1",
                              description="random seed of the dispatcher's order stream"),
        DeclareLaunchArgument("start_offset", default_value="0.0",
                              description="jobs only: shift every start position this fraction "
                                          "of the way round the loop"),
        DeclareLaunchArgument("metrics_port", default_value="8000",
                              description="monitor's Prometheus port (0 = off)"),
        DeclareLaunchArgument("control_port", default_value="8001",
                              description="control panel web page port"),
        DeclareLaunchArgument("mqtt_host", default_value="localhost",
                              description="MQTT broker for telemetry and layout switching "
                                          "(off: no MQTT)"),
        DeclareLaunchArgument("mqtt_port", default_value="1883", description="MQTT broker port"),
        DeclareLaunchArgument("alerts", default_value="true",
                              description="send alerts (ntfy, desktop, Grafana)"),
        DeclareLaunchArgument("alerts_port", default_value="8002",
                              description="alerts API port (Ack buttons, Grafana panel)"),
        DeclareLaunchArgument("ntfy_url", default_value="http://localhost:8090",
                              description="ntfy server for alerts (off: none)"),
        DeclareLaunchArgument("ntfy_topic", default_value="fleet-alerts",
                              description="ntfy topic to subscribe to"),
        DeclareLaunchArgument("ntfy_public_topic", default_value="off",
                              description="also send to public ntfy.sh on this topic "
                                          "(anyone who knows it can read it)"),
        DeclareLaunchArgument("desktop_alerts", default_value="true",
                              description="desktop notifications for alerts"),
        DeclareLaunchArgument("escalate_after_s", default_value="300",
                              description="resend an unacknowledged critical alert after"),
        DeclareLaunchArgument("no_progress_s", default_value="20",
                              description="NO_PROGRESS: a robot with somewhere to go that "
                                          "gets no closer for this long"),
        DeclareLaunchArgument("jam_s", default_value="15",
                              description="JAM: 2+ robots stuck this long behind a stopped one"),
        DeclareLaunchArgument("jam_fault_s", default_value="60",
                              description="a jam this long faults its robot for an operator "
                                          "(0 = never)"),
        OpaqueFunction(function=make_nodes),
    ])
