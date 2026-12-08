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
from fleet_interfaces.srv import ClearFault, InjectFault
from launch.launch_description_sources import PythonLaunchDescriptionSource


@pytest.mark.launch_test
def generate_test_description():
    fleet = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("fleet_bringup"), "launch", "fleet.launch.py")),
        # No ports, no MQTT, no alerts: the test can run beside a fleet that is already up.
        launch_arguments={"robots": "3", "metrics_port": "0", "control": "false",
                          "mqtt_host": "off", "alerts": "false"}.items(),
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


    def call(self, srv_type, name, request):
        client = self.node.create_client(srv_type, name)
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=10.0), f"{name} not available")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
            self.assertIsNotNone(future.result(), f"{name} did not reply")
            return future.result()
        finally:
            self.node.destroy_client(client)

    def state_of(self, summary, robot_id):
        return next((r.state for r in summary.robots if r.robot_id == robot_id), None)

    def test_injected_stall_is_caught_and_cleared(self):
        self.wait_for_summary(lambda s: s.healthy == 3, timeout_s=20.0)
        reply = self.call(InjectFault, "/r2/inject_fault", InjectFault.Request(fault="MOTOR_STALL", enable=True))
        self.assertTrue(reply.success, reply.message)
        summary = self.wait_for_summary(lambda s: self.state_of(s, "r2") == "FAULTED", timeout_s=20.0)
        self.assertEqual(self.state_of(summary, "r2"), "FAULTED")
        self.call(InjectFault, "/r2/inject_fault", InjectFault.Request(fault="MOTOR_STALL", enable=False))
        reply = self.call(ClearFault, "/fleet/clear_fault", ClearFault.Request(robot_id="r2", fault="MOTOR_STALL"))
        self.assertTrue(reply.success, reply.message)
        summary = self.wait_for_summary(lambda s: self.state_of(s, "r2") == "HEALTHY", timeout_s=20.0)
        self.assertEqual(self.state_of(summary, "r2"), "HEALTHY")

    def test_silent_robot_goes_offline(self):
        self.wait_for_summary(lambda s: s.healthy >= 2, timeout_s=20.0)
        self.call(InjectFault, "/r3/inject_fault", InjectFault.Request(fault="HEARTBEAT_TIMEOUT", enable=True))
        summary = self.wait_for_summary(lambda s: self.state_of(s, "r3") == "OFFLINE", timeout_s=15.0)
        self.assertEqual(self.state_of(summary, "r3"), "OFFLINE")
        self.call(InjectFault, "/r3/inject_fault", InjectFault.Request(fault="HEARTBEAT_TIMEOUT", enable=False))
        summary = self.wait_for_summary(lambda s: self.state_of(s, "r3") == "HEALTHY", timeout_s=15.0)
        self.assertEqual(self.state_of(summary, "r3"), "HEALTHY")

@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_processes_exit_cleanly(self, proc_info):
        # Ctrl-C (SIGINT) from launch must not crash any node: exit code 0, or -2 for SIGINT.
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2])
