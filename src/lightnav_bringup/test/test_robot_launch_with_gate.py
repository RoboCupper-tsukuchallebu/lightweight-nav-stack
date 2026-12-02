"""robot.launch.py with the default safety_gate:=true brings all six lifecycle nodes to active and the supervisor exits 0.

launch_testing runs the unittest.TestCase classes of this module while the launch is up (a plain `def test_...` function
is not run), so the checks must be in a TestCase. The sibling test_robot_launch_without_gate.py covers safety_gate:=false.
"""

import time
import unittest
from pathlib import Path

import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from lifecycle_msgs.msg import State, Transition
from lightnav_bringup.lifecycle_supervisor import RclpyLifecycleNodeDriver
from rclpy.node import Node

# <repository>/src/lightnav_bringup/test/<this file>
ROBOT_CONFIG_PATH = Path(__file__).resolve().parents[3] / "docker" / "config" / "robot.yaml"
LIFECYCLE_NODE_NAMES = (
    "obstacle_monitor",
    "pose_adapter_node",
    "planner_node",
    "lightnav_mission",
    "controller_node",
    "safety_gate_node",
)
SUPERVISOR_PROCESS_NAME = "lifecycle_supervisor"
SUPERVISOR_TIMEOUT_SECONDS = 90.0
SERVICE_TIMEOUT_SECONDS = 2.0
STAY_INACTIVE_OBSERVATION_SECONDS = 3.0


@pytest.mark.launch_test
def generate_test_description():
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory("lightnav_bringup")) / "launch" / "robot.launch.py")
        ),
        launch_arguments={"robot_config": str(ROBOT_CONFIG_PATH)}.items(),
    )
    return LaunchDescription([robot_launch, launch_testing.actions.ReadyToTest()])


class TestRobotLaunchWithGate(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.helper_node = Node("test_robot_launch_with_gate_helper")

    @classmethod
    def tearDownClass(cls):
        cls.helper_node.destroy_node()
        rclpy.shutdown()

    def test_every_node_is_active_without_a_second_request(self, proc_info):
        # The supervisor exits only after it has seen every node active or given up on it.
        proc_info.assertWaitForShutdown(process=SUPERVISOR_PROCESS_NAME, timeout=SUPERVISOR_TIMEOUT_SECONDS)
        self.assertEqual(proc_info[SUPERVISOR_PROCESS_NAME].returncode, 0)

        # Read back independently of the supervisor's own report.
        for node_name in LIFECYCLE_NODE_NAMES:
            driver = RclpyLifecycleNodeDriver(self.helper_node, node_name, SERVICE_TIMEOUT_SECONDS)
            try:
                self.assertEqual(driver.read_state_id(), State.PRIMARY_STATE_ACTIVE, f"{node_name} is not active")
            finally:
                driver.destroy()

    # unittest runs the methods in alphabetical order: "every_node" above runs before this one deactivates the gate.
    def test_gate_stopped_after_startup_stays_inactive(self, proc_info):
        # `ros2 lifecycle set /safety_gate_node deactivate` is the stop procedure of the robot (CLAUDE.md). Nothing in the
        # launch may activate the gate again once the supervisor has finished (the old OnStateTransition handler did).
        proc_info.assertWaitForShutdown(process=SUPERVISOR_PROCESS_NAME, timeout=SUPERVISOR_TIMEOUT_SECONDS)
        driver = RclpyLifecycleNodeDriver(self.helper_node, "safety_gate_node", SERVICE_TIMEOUT_SECONDS)
        try:
            self.assertTrue(driver.request_transition(Transition.TRANSITION_DEACTIVATE))
            time.sleep(STAY_INACTIVE_OBSERVATION_SECONDS)
            self.assertEqual(driver.read_state_id(), State.PRIMARY_STATE_INACTIVE)
        finally:
            driver.destroy()
