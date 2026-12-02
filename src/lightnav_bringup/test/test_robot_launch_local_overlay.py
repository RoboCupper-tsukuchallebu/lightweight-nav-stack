"""robot.launch.py with robot_local_config: a value in the overlay wins over robot.yaml in the running nodes.

launch_testing runs the unittest.TestCase classes of this module while the launch is up (a plain `def test_...`
function is not run, see test_robot_launch_without_gate.py). The overlay sets one parameter that robot.yaml also
sets (controller_node v_max) and one that robot.yaml does not set (obstacle_monitor stop_zone_y_half_m); a parameter
that only robot.yaml sets (obstacle_monitor stop_zone_x_m) must keep its robot.yaml value.
"""

import tempfile
import time
import unittest
from pathlib import Path

import launch_testing.actions
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters

# <repository>/src/lightnav_bringup/test/<this file>
ROBOT_CONFIG_PATH = Path(__file__).resolve().parents[3] / "docker" / "config" / "robot.yaml"
OVERLAY_CONTROLLER_V_MAX = 0.25
OVERLAY_STOP_ZONE_Y_HALF_M = 0.35
OVERLAY_CONTENT = {
    "controller_node": {"ros__parameters": {"v_max": OVERLAY_CONTROLLER_V_MAX}},
    "obstacle_monitor": {"ros__parameters": {"stop_zone_y_half_m": OVERLAY_STOP_ZONE_Y_HALF_M}},
}
ACTIVATION_TIMEOUT_SECONDS = 60.0
SERVICE_TIMEOUT_SECONDS = 1.0


def read_robot_yaml_parameter(node_name, parameter_name):
    with open(ROBOT_CONFIG_PATH, encoding="utf-8") as stream:
        return yaml.safe_load(stream)[node_name]["ros__parameters"][parameter_name]


@pytest.mark.launch_test
def generate_test_description():
    overlay_directory = tempfile.mkdtemp(prefix="lightnav_robot_local_")
    overlay_path = Path(overlay_directory) / "robot.local.yaml"
    overlay_path.write_text(yaml.safe_dump(OVERLAY_CONTENT), encoding="utf-8")
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory("lightnav_bringup")) / "launch" / "robot.launch.py")
        ),
        launch_arguments={
            "safety_gate": "false",
            "robot_config": str(ROBOT_CONFIG_PATH),
            "robot_local_config": str(overlay_path),
        }.items(),
    )
    return LaunchDescription([robot_launch, launch_testing.actions.ReadyToTest()])


class TestRobotLaunchLocalOverlay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.helper_node = rclpy.create_node("test_robot_local_overlay_helper")

    @classmethod
    def tearDownClass(cls):
        cls.helper_node.destroy_node()
        rclpy.shutdown()

    def call_service(self, service_type, service_name, request):
        """The response, or None while the service does not answer."""
        client = self.helper_node.create_client(service_type, service_name)
        try:
            if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_SECONDS):
                return None
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.helper_node, future, timeout_sec=SERVICE_TIMEOUT_SECONDS)
            return future.result() if future.done() else None
        finally:
            self.helper_node.destroy_client(client)

    def wait_until_active(self, node_name):
        deadline = time.monotonic() + ACTIVATION_TIMEOUT_SECONDS
        while time.monotonic() < deadline:
            response = self.call_service(GetState, f"/{node_name}/get_state", GetState.Request())
            if response is not None and response.current_state.id == State.PRIMARY_STATE_ACTIVE:
                return True
        return False

    def read_parameter(self, node_name, parameter_name):
        request = GetParameters.Request()
        request.names = [parameter_name]
        response = self.call_service(GetParameters, f"/{node_name}/get_parameters", request)
        self.assertIsNotNone(response, f"{node_name} did not answer get_parameters")
        self.assertEqual(response.values[0].type, ParameterType.PARAMETER_DOUBLE, f"{node_name} {parameter_name} is not a double")
        return response.values[0].double_value

    def test_overlay_values_win_and_other_robot_yaml_values_stay(self):
        # Positive control: both nodes started from the launch with the overlay, so a wrong value is not a failed start.
        for node_name in ("controller_node", "obstacle_monitor"):
            self.assertTrue(self.wait_until_active(node_name), f"{node_name} did not become active")

        robot_yaml_v_max = read_robot_yaml_parameter("controller_node", "v_max")
        self.assertNotEqual(robot_yaml_v_max, OVERLAY_CONTROLLER_V_MAX, "the test needs robot.yaml to differ from the overlay")
        self.assertAlmostEqual(self.read_parameter("controller_node", "v_max"), OVERLAY_CONTROLLER_V_MAX)
        self.assertAlmostEqual(
            self.read_parameter("obstacle_monitor", "stop_zone_y_half_m"), OVERLAY_STOP_ZONE_Y_HALF_M
        )
        self.assertAlmostEqual(
            self.read_parameter("obstacle_monitor", "stop_zone_x_m"),
            read_robot_yaml_parameter("obstacle_monitor", "stop_zone_x_m"),
        )

