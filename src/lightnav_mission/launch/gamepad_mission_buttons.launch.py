"""Start gamepad_mission_buttons (Issue #108): pad Y pauses the mission, pad X leaves a manual segment and resumes automatic driving.

No launch arguments: the buttons and service names are the node's read-only parameters (defaults Y = 3, X = 2).

compose runs this file instead of the executable itself because `ros2 run` ignores SIGINT in its own process, while `ros2 launch`
hands SIGINT to the node (compose `stop_signal: SIGINT`); the node then ends with exit code 0.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    gamepad_mission_buttons_node = Node(
        package="lightnav_mission",
        executable="gamepad_mission_buttons",
        name="gamepad_mission_buttons",
        namespace="",
        output="screen",
    )
    return LaunchDescription([gamepad_mission_buttons_node])
