"""One simulated AMR: steps its own MuJoCo model and publishes a Heartbeat at 2 Hz.

In the factory it also takes jobs from the dispatcher (/fleet/task) and reports
progress (/fleet/task_status). Health logic never looks at jobs.

    ros2 run fleet_sim robot_node --ros-args -p robot_id:=r1
    ros2 run fleet_sim robot_node --ros-args -p robot_id:=r1 -p viewer:=true

Faults for testing the monitor:  ros2 run fleet_sim inject_fault r1 MOTOR_STALL [off]
"""
import math
import os
import random

import rclpy
from ament_index_python.packages import get_package_share_directory
from fleet_interfaces.msg import FleetSummary, Heartbeat, Task, TaskStatus, ZoneClaim
from fleet_interfaces.srv import InjectFault
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from fleet_sim import factory_map as fm
from fleet_sim.amr import AMRSim
from fleet_sim.faults import LOW_BATTERY_PCT, OBSTACLE_RANGE_M, FaultInjector
from fleet_sim.reservation import STALE_S
from fleet_sim.route import RouteFollower, gap_ahead, nearest, nearest_ahead, yaw_from_quat
from fleet_sim.tasks import CHARGE_RATE_PCT_S, TaskRunner

PHYSICS_BATCH_S = 0.02      # 50 Hz timer, each tick runs 10 MuJoCo steps of 2 ms (500 Hz physics)
HEARTBEAT_PERIOD_S = 0.5    # 2 Hz
POSE_PERIOD_S = 0.05        # 20 Hz, smooth enough for the fleet viewer
CRUISE_RAD_S = 8.0          # wheel speed when driving straight
TURN_RAD_S = 4.0            # wheel speed when spinning in place
WALL_DISTANCE_M = 0.6       # start turning when the wall is this close
TURN_TIME_S = 1.2           # how long to spin before driving again
CLAIM_PERIOD_S = 0.1        # 10 Hz merge-zone claims
TRAFFIC_POLICIES = ("zones", "priority")   # see the "traffic" parameter
WAIT_GAP_M = 0.8            # stopped with a robot this close ahead: we are waiting for it
RENUDGE_S = 20.0            # while a jam lasts, nudge again this often


class RobotNode(Node):
    def __init__(self):
        super().__init__("robot_node")
        self.robot_id = self.declare_parameter("robot_id", "r1").value
        self.drain_rate = self.declare_parameter("drain_rate", 1.0).value
        use_viewer = self.declare_parameter("viewer", False).value
        # layout: which warehouse floor plan to drive on (fleet_sim/layouts/<name>.yaml).
        fm.use(self.declare_parameter("layout", "").value or None)
        model = self.declare_parameter("model", os.path.join(
            get_package_share_directory("fleet_sim"), "models", "arena.xml")).value

        # peers: how many other robots share the world. They become solid stand-ins that
        # follow /fleet/pose, so this robot can see them and avoid them.
        self.max_peers = self.declare_parameter("peers", 0).value
        # Traffic rules: "zones" (merge points are reserved first come, first served) or
        # "priority" (no reservations: loop traffic has right of way at every merge point).
        self.traffic = self.declare_parameter("traffic", "zones").value
        if self.traffic not in TRAFFIC_POLICIES:
            raise ValueError(f"traffic must be one of {TRAFFIC_POLICIES}, not {self.traffic!r}")
        self.sim = AMRSim(model, peers=self.max_peers)
        self.peer_slot = {}                  # robot_id -> stand-in index
        self.peer_xy = {}                    # robot_id -> latest (x, y)
        # route: flat list [x1, y1, x2, y2, ...] of a closed loop. Empty = bounce off walls.
        flat = list(self.declare_parameter("route", [0.0]).value)
        self.route = None
        # jobs: take delivery and charging jobs from the dispatcher (factory world only).
        self.runner = None
        if self.declare_parameter("jobs", False).value:
            self.runner = TaskRunner(self.declare_parameter("start_fraction", 0.0).value,
                                     self.robot_id)
            self.sim.set_pose(*self.runner.start_pose)
        elif len(flat) >= 4:
            waypoints = list(zip(flat[0::2], flat[1::2]))
            self.route = RouteFollower(waypoints)
            (x0, y0), (x1, y1) = waypoints[0], waypoints[1]
            self.sim.set_pose(x0, y0, math.atan2(y1 - y0, x1 - x0))   # start on the loop
        else:
            self.sim.set_pose(self.declare_parameter("start_x", 0.0).value,
                              self.declare_parameter("start_y", 0.0).value,
                              self.declare_parameter("start_yaw", 0.0).value)
        self.battery_pct = 100.0
        self.turn_until = 0.0
        self.faults = FaultInjector()
        self.motion_commanded = False
        self.last_sensor = 0.0
        self.battery_before_fault = None
        self.viewer = None
        if use_viewer:
            import mujoco.viewer
            self.viewer = mujoco.viewer.launch_passive(self.sim.model, self.sim.data)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(Heartbeat, "/fleet/heartbeat", qos)
        self.create_timer(PHYSICS_BATCH_S, self.physics_tick)
        self.create_timer(HEARTBEAT_PERIOD_S, self.publish_heartbeat)
        # Pose feeds the fleet viewer and the other robots' avoidance; health logic never uses it.
        self.pose_pub = self.create_publisher(PoseStamped, "/fleet/pose", qos)
        if self.max_peers:
            self.create_subscription(PoseStamped, "/fleet/pose", self.on_peer_pose, qos)
        if self.runner is not None:
            self.status_pub = self.create_publisher(TaskStatus, "/fleet/task_status", 20)
            self.create_subscription(Task, "/fleet/task", self.on_task, 20)
            self.create_timer(0.5, self.publish_status)
            self.last_status = None
            # Which robots are broken down (FAULTED or OFFLINE), so we drive round them.
            self.broken = set()
            self.create_subscription(FleetSummary, "/fleet/summary", self.on_summary, 10)
            # Merge zones, one robot at a time: our claim out, everyone's claims in.
            self.claims = {}                    # robot_id -> (zone, since, received)
            self.claim_pub = self.create_publisher(ZoneClaim, "/fleet/zone_claims", 20)
            self.create_subscription(ZoneClaim, "/fleet/zone_claims", self.on_claim, 50)
            self.create_timer(CLAIM_PERIOD_S, self.publish_claim)
            self.last_claim = None
            # Traffic jams: the monitor names us as the robot others are stuck behind (JAM).
            self.jammed_at = None               # when we were last nudged for it
            self.locked = False                 # jam latched: stand still for an operator
        self.remaining_m, self.blocked_by = -1.0, ""
        self.create_timer(POSE_PERIOD_S, self.publish_pose)
        self.create_service(InjectFault, f"/{self.robot_id}/inject_fault", self.on_inject_fault)
        self.get_logger().info(f"{self.robot_id} up, layout {fm.ACTIVE}, model {model}")

    def on_peer_pose(self, msg: PoseStamped):
        """Another robot moved: put its stand-in there. Our own pose comes back too; skip it."""
        rid = msg.header.frame_id
        if rid == self.robot_id:
            return
        if rid not in self.peer_slot:
            if len(self.peer_slot) >= self.max_peers:
                return
            self.peer_slot[rid] = len(self.peer_slot)
        p, q = msg.pose.position, msg.pose.orientation
        self.peer_xy[rid] = (p.x, p.y)
        self.sim.set_peer(self.peer_slot[rid], p.x, p.y, yaw_from_quat(q.w, q.x, q.y, q.z))

    def on_summary(self, msg: FleetSummary):
        self.broken = {r.robot_id for r in msg.robots
                       if r.state in ("FAULTED", "OFFLINE") and r.robot_id != self.robot_id}
        mine = next((r for r in msg.robots if r.robot_id == self.robot_id), None)
        if mine is None:
            return
        self.locked = "JAM" in mine.latched_faults
        if "JAM" in mine.active_faults and not self.locked:
            if self.jammed_at is None or self.sim.time - self.jammed_at >= RENUDGE_S:
                self.jammed_at = self.sim.time
                self.runner.nudge(self.sim.time)
                self.get_logger().warning("others are stuck behind me (JAM): nudged")
        elif "JAM" not in mine.active_faults:
            self.jammed_at = None

    def wall(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_claim(self, msg: ZoneClaim):
        if msg.robot_id != self.robot_id:
            self.claims[msg.robot_id] = (msg.zone, msg.since, self.wall())

    def live_claims(self):
        """{robot_id: (zone, since)} of the claims heard in the last STALE_S."""
        now = self.wall()
        return {rid: (zone, since) for rid, (zone, since, rx) in self.claims.items()
                if zone and now - rx < STALE_S}

    def publish_claim(self):
        if self.faults.silent:
            return
        c = self.runner.claim
        msg = ZoneClaim()
        msg.robot_id, msg.zone, msg.since = self.robot_id, c.zone, float(c.since)
        self.claim_pub.publish(msg)

    def on_inject_fault(self, request, response):
        response.success, response.message = self.faults.set(
            request.fault, request.enable, self.last_sensor)
        if response.success and request.fault.strip().upper() == "LOW_BATTERY":
            if request.enable:                   # sudden drop; remember the real level
                self.battery_before_fault = self.battery_pct
                self.battery_pct = min(self.battery_pct, LOW_BATTERY_PCT)
            elif self.battery_before_fault is not None:   # fault removed: like a battery swap
                self.battery_pct = max(self.battery_pct, self.battery_before_fault)
                self.battery_before_fault = None
        self.get_logger().warning(f"fault injection: {response.message}")
        return response

    def on_task(self, msg: Task):
        if msg.robot_id != self.robot_id:
            return
        if msg.kind == "cancel":
            if self.runner.cancel(msg.task_id):
                self.get_logger().info(f"job {msg.task_id} cancelled by the dispatcher")
                self.publish_status()
            return
        if self.runner.assign(
                msg.task_id, msg.kind, msg.cargo, msg.pickup, msg.dropoff):
            self.get_logger().info(f"job {msg.task_id}: {msg.kind} {msg.cargo} "
                                   f"{msg.pickup} -> {msg.dropoff}")
            self.publish_status()

    def publish_status(self):
        if self.faults.reports_silent:
            return
        r = self.runner
        msg = TaskStatus()
        msg.robot_id, msg.task_id, msg.state = self.robot_id, r.task_id, r.state
        msg.carrying, msg.cargo, msg.destination = r.carrying, r.cargo, r.destination
        msg.plan_node, msg.battery_pct = r.plan_node, float(self.battery_pct)
        msg.last_node, msg.nodes = r.last_node, list(r.queue)
        self.status_pub.publish(msg)
        self.last_status = (r.task_id, r.state, r.carrying)

    def clear_range(self, x, y, yaw):
        """Distance to the nearest thing ahead: rangefinder ray, or a robot in our lane.

        While passing a broken robot we are not in its lane any more, so only the
        rangefinder watches it (it still stops us if we would actually hit it).
        """
        if self.faults.obstacle:                 # something right in front of us
            return OBSTACLE_RANGE_M
        passing = self.runner is not None and self.runner.detour
        others = [xy for rid, xy in self.peer_xy.items()
                  if not (passing and rid in self.broken)]
        return nearest(self.sim.range_m(), gap_ahead(x, y, yaw, others))

    def drive_pattern(self):
        """Follow the route if there is one; otherwise bounce off walls."""
        (x, y, _), quat = self.sim.pose()
        yaw = yaw_from_quat(*quat)
        forced = self.faults.misbehave(x, y, yaw, self.sim.time, self.clear_range(x, y, yaw))
        if forced is not None:                   # WRONG_WAY or YIELD_LOOP: off its plan
            if self.runner is not None:
                self.track_traffic(x, y, yaw, forced)
            return forced
        if self.runner is not None:
            if self.locked:                      # jam latched: wait for an operator
                self.remaining_m, self.blocked_by = -1.0, ""
                return 0.0, 0.0
            broken = [xy for rid, xy in self.peer_xy.items() if rid in self.broken]
            zones = self.max_peers and self.traffic == "zones"
            peers = dict(self.peer_xy) if zones else None
            named = dict(self.peer_xy) if self.max_peers and not zones else None
            wheels = self.runner.command(
                x, y, yaw, self.clear_range(x, y, yaw), self.sim.time, self.battery_pct,
                list(self.peer_xy.values()), broken, peers=peers, claims=self.live_claims(),
                broken_ids=self.broken, wall=self.wall(), named=named)
            self.track_traffic(x, y, yaw, wheels)
            return wheels
        if self.route is not None:
            return self.route.command(x, y, yaw, self.clear_range(x, y, yaw))
        if self.sim.time < self.turn_until:
            return -TURN_RAD_S, TURN_RAD_S
        rng = self.clear_range(x, y, yaw)
        if 0 < rng < WALL_DISTANCE_M:
            self.turn_until = self.sim.time + TURN_TIME_S
            return -TURN_RAD_S, TURN_RAD_S
        return CRUISE_RAD_S, CRUISE_RAD_S

    def track_traffic(self, x, y, yaw, wheels):
        """For the heartbeat: drive left to the destination, and who we are waiting for."""
        r = self.runner
        self.remaining_m = r.remaining_m(x, y)
        self.blocked_by = ""
        if wheels != (0.0, 0.0) or r.state in ("loading", "unloading", "charging"):
            return
        if r.waiting_for:
            self.blocked_by = r.waiting_for                  # its turn at a merge point
            return
        watch = {rid: xy for rid, xy in self.peer_xy.items()
                 if not (r.detour and rid in self.broken)}
        rid, gap = nearest_ahead(x, y, yaw, watch)
        if rid and gap < WAIT_GAP_M:
            self.blocked_by = rid                            # queued behind it

    def physics_tick(self):
        # Faults sit between what the robot wants and what reaches the motors.
        left, right, self.motion_commanded = self.faults.wheels(*self.drive_pattern())
        self.sim.drive(left, right)
        self.sim.step(PHYSICS_BATCH_S)
        # Battery: a small idle draw plus a share proportional to wheel effort (%/s).
        effort = (abs(left) + abs(right)) / (2 * CRUISE_RAD_S)
        self.battery_pct = max(0.0, self.battery_pct
                               - self.drain_rate * (0.02 + 0.08 * effort) * PHYSICS_BATCH_S)
        if self.runner is not None:
            if self.runner.state == "charging":
                self.battery_pct = min(100.0, self.battery_pct + CHARGE_RATE_PCT_S * PHYSICS_BATCH_S)
            if (self.runner.task_id, self.runner.state, self.runner.carrying) != self.last_status:
                self.publish_status()             # tell the dispatcher at once
        if self.viewer is not None:
            self.viewer.sync()

    def publish_pose(self):
        if self.faults.silent:
            return
        (x, y, z), (qw, qx, qy, qz) = self.sim.pose()
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.robot_id      # which robot this pose belongs to
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.w, msg.pose.orientation.x = qw, qx
        msg.pose.orientation.y, msg.pose.orientation.z = qy, qz
        self.pose_pub.publish(msg)

    def publish_heartbeat(self):
        if self.faults.reports_silent:
            return
        rng = OBSTACLE_RANGE_M if self.faults.obstacle else self.sim.range_m()
        msg = Heartbeat()
        msg.robot_id = self.robot_id
        msg.stamp = self.get_clock().now().to_msg()
        msg.battery_pct = float(self.battery_pct)
        # Real sensors are noisy; a value that stops changing means the sensor is stuck.
        self.last_sensor = rng + random.gauss(0.0, 0.002) if rng > 0 else rng
        msg.sensor_value = float(self.faults.sensor(self.last_sensor))
        msg.motion_commanded = self.motion_commanded
        msg.encoder_ticks = self.sim.encoder_ticks()
        msg.estop = self.faults.estop
        msg.route_remaining_m = float(self.remaining_m)
        msg.blocked_by = self.blocked_by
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
    except RuntimeError:
        if rclpy.ok():
            raise
        # Ctrl-C landed while rclpy was taking a message: shutting down, not a crash.
    finally:
        if node is not None and node.viewer is not None:
            node.viewer.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
