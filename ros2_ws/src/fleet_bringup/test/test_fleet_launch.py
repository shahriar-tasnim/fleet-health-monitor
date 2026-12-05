"""Launch test: start the real fleet and check it from the outside, like an operator would.

Run with:  colcon test --packages-select fleet_bringup --event-handlers console_direct+
"""
import os
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from fleet_interfaces.msg import FleetSummary
from launch.launch_description_sources import PythonLaunchDescriptionSource


@pytest.mark.launch_test
def generate_test_description():
    fleet = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("fleet_bringup"), "launch", "fleet.launch.py")),
        launch_arguments={"robots": "3"}.items(),
    )
    return launch.LaunchDescription([fleet, launch_testing.actions.ReadyToTest()])


class TestFleetComesUp(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("fleet_launch_test")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_for_summary(self, predicate, timeout_s):
        """Spin until a /fleet/summary message satisfies predicate, or time runs out."""
        latest = []
        sub = self.node.create_subscription(FleetSummary, "/fleet/summary", latest.append, 10)
        try:
            end = time.monotonic() + timeout_s
            while time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.2)
                if latest and predicate(latest[-1]):
                    return latest[-1]
            return latest[-1] if latest else None
        finally:
            self.node.destroy_subscription(sub)

    def test_all_three_robots_become_healthy(self):
        summary = self.wait_for_summary(lambda s: s.healthy == 3, timeout_s=20.0)
        self.assertIsNotNone(summary, "no /fleet/summary received")
        self.assertEqual(summary.total, 3)
        self.assertEqual(summary.healthy, 3, [(r.robot_id, r.state) for r in summary.robots])
        self.assertEqual(sorted(r.robot_id for r in summary.robots), ["r1", "r2", "r3"])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_processes_exit_cleanly(self, proc_info):
        # Ctrl-C (SIGINT) from launch must not crash any node: exit code 0, or -2 for SIGINT.
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2])
