"""Play a benchmark injection schedule against the running fleet.

    python -m fleet_bench.scenarios --robots 10 --minutes 120 --seed 1 --out schedule.json
    ros2 run fleet_sim bench_injector --ros-args -p schedule:=schedule.json \
        -p out_dir:=bench_runs/run01

Turns each fault on and off through /<robot>/inject_fault at the scheduled times (seconds
from this node's start), clears what the monitor latches through /fleet/clear_fault, and
appends every finished injection, with the absolute times it was really applied, to
out_dir/applied.jsonl for the labeller. Zone injections (S6) pick their robots when they
fire, from the latest poses. Logic: fleet_bench.player (no ROS); this file only talks ROS.
"""
import json
import os

import rclpy
from fleet_bench.player import Player
from fleet_bench.scenarios import Injection
from fleet_bench.vda import JsonlWriter
from fleet_interfaces.srv import ClearFault, InjectFault
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


class BenchInjector(Node):
    def __init__(self):
        super().__init__("bench_injector")
        path = self.declare_parameter("schedule", "").value
        out = self.declare_parameter("out_dir", "bench_runs/run").value
        if not path:
            self.get_logger().error("bench_injector needs -p schedule:=<schedule.json>")
            raise SystemExit(2)
        with open(path, encoding="utf-8") as f:
            sched = json.load(f)
        injections = [Injection.from_dict(d) for d in sched["injections"]]
        self.player = Player(injections, seed=int(sched.get("seed", 0)))
        os.makedirs(out, exist_ok=True)
        self.applied = JsonlWriter(os.path.join(out, "applied.jsonl"))
        self.written = 0
        self.poses = {}
        self.inject = {}                                # robot -> InjectFault client
        self.clear = self.create_client(ClearFault, "/fleet/clear_fault")
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PoseStamped, "/fleet/pose", self.on_pose, qos)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(f"{len(injections)} injections from {path}, logging to {out}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg: PoseStamped):
        self.poses[msg.header.frame_id] = (msg.pose.position.x, msg.pose.position.y)

    def client_for(self, robot):
        if robot not in self.inject:
            self.inject[robot] = self.create_client(InjectFault, f"/{robot}/inject_fault")
        return self.inject[robot]

    def tick(self):
        for a in self.player.tick(self.now(), dict(self.poses)):
            if a.kind == "clear":
                self.clear.call_async(ClearFault.Request(robot_id=a.robot, fault=a.fault))
            else:
                self.client_for(a.robot).call_async(
                    InjectFault.Request(fault=a.fault, enable=a.kind == "on"))
            self.get_logger().info(f"{a.kind} {a.fault} on {a.robot}")
        for inj in self.player.applied[self.written:]:
            self.applied.write(inj.to_dict())
        self.written = len(self.player.applied)
        for inj in self.player.skipped:
            self.get_logger().warning(f"skipped {inj.iid} ({inj.sid}): robots busy or unknown")
        self.player.skipped.clear()
        if self.player.done:
            self.get_logger().info("schedule finished")
            self.applied.close()
            raise SystemExit(0)


def main():
    try:
        rclpy.init()
        rclpy.spin(BenchInjector())
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
