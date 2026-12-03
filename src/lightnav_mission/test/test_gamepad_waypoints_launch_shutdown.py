"""`ros2 launch lightnav_mission gamepad_waypoints.launch.py` starts the node and stops with exit code 0 on SIGINT.

The test starts the launch as a process, waits until the node has made its output file (it does that at start) and sends SIGINT to
that `ros2 launch` process only, like `docker compose stop` does through tini (compose `stop_signal: SIGINT`).
`ros2 run` would ignore this signal in its own process, which is why compose does not use it.
"""

import os
import signal
import tempfile
import time
import unittest
from pathlib import Path

import launch
import launch.actions
import launch_testing
import launch_testing.actions
import pytest

NODE_START_TIMEOUT_SECONDS = 30.0
POLL_PERIOD_SECONDS = 0.1


@pytest.mark.launch_test
def generate_test_description():
    output_directory = Path(tempfile.mkdtemp(prefix="lightnav_gamepad_waypoints_launch_"))
    launch_process = launch.actions.ExecuteProcess(
        cmd=[
            "ros2", "launch", "lightnav_mission", "gamepad_waypoints.launch.py",
            f"output_directory:={output_directory}",
            # `resume_file` is left out on purpose: the default (empty) must start the node with a new file.
        ],
        output="screen",
    )
    description = launch.LaunchDescription([launch_process, launch_testing.actions.ReadyToTest()])
    return description, {"launch_process": launch_process, "output_directory": output_directory}


class TestGamepadWaypointsLaunchStartsAndStops(unittest.TestCase):
    def test_node_makes_a_new_file_and_receives_sigint(self, launch_process, output_directory):
        deadline = time.monotonic() + NODE_START_TIMEOUT_SECONDS
        while time.monotonic() < deadline and not list(output_directory.glob("gamepad_*.yaml")):
            time.sleep(POLL_PERIOD_SECONDS)
        self.assertTrue(list(output_directory.glob("gamepad_*.yaml")), "the node did not make its waypoint file")
        os.kill(launch_process.process_details["pid"], signal.SIGINT)


@launch_testing.post_shutdown_test()
class TestGamepadWaypointsLaunchShutdown(unittest.TestCase):
    def test_launch_exits_with_code_zero_after_sigint(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
