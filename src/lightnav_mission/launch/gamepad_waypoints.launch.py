"""Start gamepad_waypoints (Issue #109): a pad button registers the current pose as a waypoint, another undoes the last one.

Launch arguments:
  output_directory  Directory of the new gamepad_<UTC date and time>.yaml. Passed to the node's `output_directory` parameter.
  resume_file       A gamepad_*.yaml written by an earlier run, to append to. `none` (default) = make a new file. `none` and an empty
                    value are not passed to the node: `-p resume_file:=` (nothing after the colon) cannot be parsed by rcl, and the
                    node's own default of the parameter is already "". compose writes `resume_file:=${LIGHTNAV_GAMEPAD_RESUME_FILE:-none}`
                    because `ros2 launch` itself refuses `resume_file:=` (nothing after the colon) as a malformed launch argument,
                    before this file is read; so a sentinel, not an empty string, says "no file".

compose runs this file instead of the executable itself because `ros2 run` ignores SIGINT in its own process, while `ros2 launch`
hands SIGINT to the node (compose `stop_signal: SIGINT`); the node then ends with exit code 0.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_OUTPUT_DIRECTORY = "/data/waypoints"
NO_RESUME_FILE = "none"  # the value of resume_file that means "make a new file"


def launch_setup(context, *args, **kwargs):
    parameters = {"output_directory": LaunchConfiguration("output_directory").perform(context)}
    resume_file = LaunchConfiguration("resume_file").perform(context)
    if resume_file not in ("", NO_RESUME_FILE):
        parameters["resume_file"] = resume_file
    gamepad_waypoints_node = Node(
        package="lightnav_mission",
        executable="gamepad_waypoints",
        name="gamepad_waypoints",
        namespace="",
        output="screen",
        parameters=[parameters],
    )
    return [gamepad_waypoints_node]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "output_directory",
                default_value=DEFAULT_OUTPUT_DIRECTORY,
                description="Directory where a new gamepad_<UTC date and time>.yaml is made",
            ),
            DeclareLaunchArgument(
                "resume_file",
                default_value=NO_RESUME_FILE,
                description="gamepad_*.yaml of an earlier run to append to; none (or empty) = make a new file",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
