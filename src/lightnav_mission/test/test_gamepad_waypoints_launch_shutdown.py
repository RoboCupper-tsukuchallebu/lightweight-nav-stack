"""`ros2 launch lightnav_mission gamepad_waypoints.launch.py` starts the node and stops it cleanly on SIGINT.

The test starts the launch as a process with the same arguments as compose (`resume_file:=none`), waits until the node has logged that it
started (the whole constructor has run, so SIGINT cannot cut it short) and sends SIGINT to that `ros2 launch` process only, like
`docker compose stop` does through tini (compose `stop_signal: SIGINT`). `ros2 run` would ignore this signal in its own process, which
is why compose does not use it. Afterwards the output must say that the node finished cleanly: the exit code of `ros2 launch` alone is 0
even when its child died of the signal.
"""

import os
import signal
import tempfile
import unittest
from pathlib import Path

import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest

NODE_START_TIMEOUT_SECONDS = 60.0
LOG_STREAM = "stdout"
STARTED_LOG_LINE = "起動した:"  # GamepadWaypointsNode.__init__ logs this as its last step
NODE_FINISHED_CLEANLY_LOG_LINE = "[gamepad_waypoints-1]: process has finished cleanly"
NODE_DIED_LOG_LINE = "process has died"
NODE_SIGINT_SENT_LOG_LINE = "[gamepad_waypoints-1]: sending signal 'SIGINT'"
SHUTDOWN_TIMEOUT_SECONDS = 8.0


@pytest.mark.launch_test
def generate_test_description():
    output_directory = Path(tempfile.mkdtemp(prefix="lightnav_gamepad_waypoints_launch_"))
    launch_process = launch.actions.ExecuteProcess(
        cmd=[
            "ros2", "launch", "lightnav_mission", "gamepad_waypoints.launch.py",
            f"output_directory:={output_directory}",
            "resume_file:=none",  # what compose passes when LIGHTNAV_GAMEPAD_RESUME_FILE is unset or empty
        ],
        output="screen",
    )
    description = launch.LaunchDescription([launch_process, launch_testing.actions.ReadyToTest()])
    return description, {"launch_process": launch_process, "output_directory": output_directory}


class TestGamepadWaypointsLaunchStartsAndStops(unittest.TestCase):
    def test_node_makes_a_new_file_and_receives_sigint(self, launch_process, output_directory, proc_output):
        proc_output.assertWaitFor(
            STARTED_LOG_LINE, process=launch_process, timeout=NODE_START_TIMEOUT_SECONDS, stream=LOG_STREAM)
        self.assertTrue(list(output_directory.glob("gamepad_*.yaml")), "the node did not make its waypoint file")
        os.kill(launch_process.process_details["pid"], signal.SIGINT)
        # Wait until `ros2 launch` has handed the SIGINT on to the node before this test returns. launch_testing then sends its own SIGINT
        # to every process still running; in about 1 run in 20 of an earlier version of this test (which returned right after os.kill) the node got no
        # SIGINT and hung until the 5 s escalation to SIGTERM; the log then showed two SIGINTs at `ros2 launch` and no forwarding. `docker compose stop` sends one SIGINT only.
        proc_output.assertWaitFor(
            NODE_SIGINT_SENT_LOG_LINE, process=launch_process, timeout=SHUTDOWN_TIMEOUT_SECONDS, stream=LOG_STREAM)


@launch_testing.post_shutdown_test()
class TestGamepadWaypointsLaunchShutdown(unittest.TestCase):
    def test_launch_exits_with_code_zero_after_sigint(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)

    def test_node_finishes_cleanly_and_does_not_die(self, proc_output, launch_process):
        # `ros2 launch` exits with 0 even when its child died of the signal; only its log tells how the node ended.
        output = "".join(chunk.text.decode(errors="replace") for chunk in proc_output[launch_process])

        self.assertIn(NODE_FINISHED_CLEANLY_LOG_LINE, output)
        self.assertNotIn(NODE_DIED_LOG_LINE, output)
