"""Fleet viewer: draws every robot in one shared MuJoCo arena.

Each robot still simulates in its own world. This node only *draws*: it copies each
robot's published pose into one scene and colours its light ring by health state.
A carton on a robot's deck means it is carrying a part; the top-left panel lists jobs.
Parts ride the conveyor from CNC-1 to CNC-2 (just for looks: robots never touch them).

    ros2 run fleet_sim fleet_viewer --ros-args -p robots:="[r1, r2, r3]"
    ros2 run fleet_sim fleet_viewer --ros-args -p snapshot:=/tmp/fleet.png   # no window
    ros2 run fleet_sim fleet_viewer --ros-args -p world:=fleet_arena.xml     # plain arena
"""
import os
import time

import mujoco
import mujoco.viewer
import rclpy
from ament_index_python.packages import get_package_share_directory
from fleet_interfaces.msg import FleetSummary, TaskStatus
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

# Light-ring colour per health state (RGBA).
STATE_COLOURS = {
    "UNKNOWN": [0.05, 0.45, 0.95, 1],    # blue
    "HEALTHY": [0.10, 0.80, 0.30, 1],    # green
    "DEGRADED": [0.95, 0.65, 0.05, 1],   # amber
    "FAULTED": [0.90, 0.10, 0.10, 1],    # red
    "OFFLINE": [0.35, 0.35, 0.38, 1],    # grey
}

CARTON = [0.72, 0.55, 0.33]
STATE_WORDS = {"idle": "idle", "to_pickup": "to", "loading": "loading at",
               "to_dropoff": "carrying", "unloading": "unloading at",
               "to_charger": "to charger", "charging": "charging at", "leaving_dock": "leaving dock"}

BELT_START, BELT_END = -3.9, 3.9    # conveyor ends (m along x): parts appear and vanish here
BELT_SPEED = 0.25                   # m/s


def belt_x(start_x, seconds):
    """Where a conveyor part that started at start_x is after `seconds`, looping end to start."""
    length = BELT_END - BELT_START
    return BELT_START + (start_x - BELT_START + BELT_SPEED * seconds) % length


def build_fleet_model(models_dir: str, robot_ids, world: str = "factory.xml"):
    """One world plus one AMR per robot, each with a prefix: r1_base, r2_accent, ..."""
    arena = mujoco.MjSpec.from_file(os.path.join(models_dir, world))
    for robot_id in robot_ids:
        robot = mujoco.MjSpec.from_file(os.path.join(models_dir, "fleet_amr.xml"))
        # A carton on the deck, hidden (alpha 0) until the robot is carrying something.
        robot.body("base").add_geom(name="cargo", type=mujoco.mjtGeom.mjGEOM_BOX,
                                    pos=[-0.06, 0, 0.2], size=[0.12, 0.13, 0.07],
                                    rgba=CARTON + [0], contype=0, conaffinity=0)
        arena.attach(robot, prefix=f"{robot_id}_", frame=arena.worldbody.add_frame())
    return arena.compile()


class FleetViewer(Node):
    def __init__(self):
        super().__init__("fleet_viewer")
        self.robot_ids = [r for r in self.declare_parameter("robots", ["r1", "r2", "r3"]).value if r]
        self.snapshot = self.declare_parameter("snapshot", "").value
        world = self.declare_parameter("world", "factory.xml").value
        models_dir = os.path.join(get_package_share_directory("fleet_sim"), "models")

        self.model = build_fleet_model(models_dir, self.robot_ids, world)
        self.data = mujoco.MjData(self.model)
        self.qpos_adr = {r: self.model.jnt_qposadr[self.model.joint(f"{r}_root").id]
                         for r in self.robot_ids}
        self.ring_mat = {r: self.model.material(f"{r}_accent").id for r in self.robot_ids}
        self.cargo_geom = {r: self.model.geom(f"{r}_cargo").id for r in self.robot_ids}
        self.health = {r: "UNKNOWN" for r in self.robot_ids}
        self.jobs = {}                              # robot_id -> latest TaskStatus
        # Conveyor parts (factory world only): remember where each one starts.
        self.belt = [(g, float(self.model.geom_pos[g][0])) for g in range(self.model.ngeom)
                     if (self.model.geom(g).name or "").startswith("conv_part")]
        self.started = time.monotonic()
        for i, r in enumerate(self.robot_ids):     # park robots apart until their first pose
            self.data.qpos[self.qpos_adr[r]:self.qpos_adr[r] + 3] = [-6.4 + 0.6 * i, -4.6, 0.055]
        mujoco.mj_forward(self.model, self.data)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PoseStamped, "/fleet/pose", self.on_pose, qos)
        self.create_subscription(FleetSummary, "/fleet/summary", self.on_summary, 10)
        self.create_subscription(TaskStatus, "/fleet/task_status", self.on_task_status, 50)

        if self.snapshot:
            self.create_timer(5.0, self.save_snapshot)
            self.viewer = None
        else:
            self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
            self.create_timer(1 / 30, self.redraw)   # 30 fps
        self.get_logger().info(f"fleet viewer drawing {self.robot_ids}")

    def on_pose(self, msg: PoseStamped):
        adr = self.qpos_adr.get(msg.header.frame_id)
        if adr is None:
            return                                  # a robot we were not told to draw
        p, q = msg.pose.position, msg.pose.orientation
        self.data.qpos[adr:adr + 7] = [p.x, p.y, p.z, q.w, q.x, q.y, q.z]

    def on_summary(self, msg: FleetSummary):
        for robot in msg.robots:
            mat = self.ring_mat.get(robot.robot_id)
            if mat is not None:
                self.model.mat_rgba[mat] = STATE_COLOURS.get(robot.state, STATE_COLOURS["UNKNOWN"])
                self.health[robot.robot_id] = robot.state

    def on_task_status(self, msg: TaskStatus):
        geom = self.cargo_geom.get(msg.robot_id)
        if geom is None:
            return
        self.model.geom_rgba[geom] = CARTON + [1.0 if msg.carrying else 0.0]
        self.jobs[msg.robot_id] = msg

    def job_panel(self):
        """Two text columns for the top-left overlay: robot + health, and what it is doing."""
        left, right = [], []
        for r in self.robot_ids:
            s = self.jobs.get(r)
            left.append(f"{r}  {self.health[r]}")
            if s is None:
                right.append("-")
                continue
            what = STATE_WORDS.get(s.state, s.state)
            cargo = f"{s.cargo} -> " if s.state == "to_dropoff" else ""
            doing = "idle" if s.state == "idle" else f"{what} {cargo}{s.destination}"
            right.append(f"{doing}   battery {s.battery_pct:.0f}%")
        return "\n".join(left), "\n".join(right)

    def move_belt(self):
        seconds = time.monotonic() - self.started
        for geom, start_x in self.belt:
            self.model.geom_pos[geom][0] = belt_x(start_x, seconds)

    def redraw(self):
        if not self.viewer.is_running():            # window closed: stop the node
            raise SystemExit
        self.move_belt()
        mujoco.mj_forward(self.model, self.data)     # kinematics only: no physics here
        if self.jobs:
            left, right = self.job_panel()
            self.viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_100,
                                   mujoco.mjtGridPos.mjGRID_TOPLEFT, left, right))
        self.viewer.sync()

    def save_snapshot(self):
        self.move_belt()
        mujoco.mj_forward(self.model, self.data)
        with mujoco.Renderer(self.model, 900, 1600) as renderer:
            renderer.update_scene(self.data, camera="overview")
            import PIL.Image
            tmp = self.snapshot + ".tmp.png"
            PIL.Image.fromarray(renderer.render()).save(tmp)
            os.replace(tmp, self.snapshot)          # atomic: readers never see half a file
        self.get_logger().info(f"saved {self.snapshot}")


def main():
    node = None
    try:
        rclpy.init()
        node = FleetViewer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        if node is not None and node.viewer is not None:
            node.viewer.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
