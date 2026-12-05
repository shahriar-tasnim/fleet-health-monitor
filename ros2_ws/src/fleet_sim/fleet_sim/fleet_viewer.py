"""Fleet viewer: draws every robot in one shared MuJoCo arena.

Each robot still simulates in its own world. This node only *draws*: it copies each
robot's published pose into one scene and colours its light ring by health state.

    ros2 run fleet_sim fleet_viewer --ros-args -p robots:="[r1, r2, r3]"
    ros2 run fleet_sim fleet_viewer --ros-args -p snapshot:=/tmp/fleet.png   # no window
"""
import os

import mujoco
import mujoco.viewer
import rclpy
from ament_index_python.packages import get_package_share_directory
from fleet_interfaces.msg import FleetSummary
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


def build_fleet_model(models_dir: str, robot_ids):
    """One arena plus one AMR per robot, each with a prefix: r1_base, r2_accent, ..."""
    arena = mujoco.MjSpec.from_file(os.path.join(models_dir, "fleet_arena.xml"))
    for robot_id in robot_ids:
        robot = mujoco.MjSpec.from_file(os.path.join(models_dir, "fleet_amr.xml"))
        arena.attach(robot, prefix=f"{robot_id}_", frame=arena.worldbody.add_frame())
    return arena.compile()


class FleetViewer(Node):
    def __init__(self):
        super().__init__("fleet_viewer")
        self.robot_ids = [r for r in self.declare_parameter("robots", ["r1", "r2", "r3"]).value if r]
        self.snapshot = self.declare_parameter("snapshot", "").value
        models_dir = os.path.join(get_package_share_directory("fleet_sim"), "models")

        self.model = build_fleet_model(models_dir, self.robot_ids)
        self.data = mujoco.MjData(self.model)
        self.qpos_adr = {r: self.model.jnt_qposadr[self.model.joint(f"{r}_root").id]
                         for r in self.robot_ids}
        self.ring_mat = {r: self.model.material(f"{r}_accent").id for r in self.robot_ids}
        for i, r in enumerate(self.robot_ids):     # park robots apart until their first pose
            self.data.qpos[self.qpos_adr[r]:self.qpos_adr[r] + 3] = [-2.5 + 0.6 * i, -2.5, 0.055]
        mujoco.mj_forward(self.model, self.data)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PoseStamped, "/fleet/pose", self.on_pose, qos)
        self.create_subscription(FleetSummary, "/fleet/summary", self.on_summary, 10)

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

    def redraw(self):
        if not self.viewer.is_running():            # window closed: stop the node
            raise SystemExit
        mujoco.mj_forward(self.model, self.data)     # kinematics only: no physics here
        self.viewer.sync()

    def save_snapshot(self):
        mujoco.mj_forward(self.model, self.data)
        with mujoco.Renderer(self.model, 720, 1280) as renderer:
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
