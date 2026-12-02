"""Start the lightnav nodes of the robot and drive every lifecycle node through configure -> activate.

Launch arguments:
  robot_config  YAML with the parameters of the nodes (the top-level keys are the node names below).
  robot_local_config
                YAML with the parameters tuned on site (default /config/robot.local.yaml, written by tsukuchalle_viewer).
                Read after robot_config, so its values win. A missing, empty or comment-only file is ignored.
  safety_gate   "true" (default) also starts safety_gate_node, the only node of the stack that publishes /cmd_vel.
                "false" leaves it out: only for teaching drives (record_waypoints with the gamepad), never for
                following waypoints.
"""

from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.descriptions import ParameterFile
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

# (package, executable, node name). The node name is the key in robot.yaml and what `ros2 lifecycle` uses.
NAV_NODES = (
    ("lightnav_obstacle_monitor", "obstacle_monitor_node", "obstacle_monitor"),
    ("lightnav_pose_adapter", "pose_adapter_node", "pose_adapter_node"),
    ("lightnav_planner", "planner_node", "planner_node"),
    ("lightnav_mission", "mission_node", "lightnav_mission"),
    ("lightnav_controller", "controller_node", "controller_node"),
)
SAFETY_GATE_NODE = ("lightnav_safety_gate", "safety_gate_node", "safety_gate_node")
DEFAULT_ROBOT_LOCAL_CONFIG = "/config/robot.local.yaml"


def find_local_overlay(local_config_path):
    """The path of the on-site overlay when it holds parameters, else None.

    The overlay is optional: no file, a directory (what Docker makes of a missing bind-mount source) and a file
    without any YAML content (empty, or comments only) all mean "nothing tuned on site". A file with content that
    is not valid YAML is an error: starting with half of the site values silently dropped would be worse.
    (lightnav_localization/launch/localization.launch.py has the same rule; the two packages do not depend on each other.)
    """
    if not local_config_path:
        return None
    local_config = Path(local_config_path)
    if not local_config.is_file():
        return None
    try:
        content = yaml.safe_load(local_config.read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        raise RuntimeError(f"{local_config} is not valid YAML: {error}") from error
    return None if content is None else str(local_config)


def build_parameter_files(robot_config_path, local_config_path):
    """Parameter files of every node: robot.yaml first, then the on-site overlay (the later file wins)."""
    parameter_files = [ParameterFile(robot_config_path, allow_substs=False)]
    local_overlay = find_local_overlay(local_config_path)
    if local_overlay is not None:
        parameter_files.append(ParameterFile(local_overlay, allow_substs=False))
    return parameter_files


def build_lifecycle_entities(package, executable, node_name, parameter_files):
    node = LifecycleNode(
        package=package,
        executable=executable,
        name=node_name,
        namespace="",
        output="screen",
        parameters=parameter_files,
    )
    activate_after_configure = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=node,
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )
    configure = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(node), transition_id=Transition.TRANSITION_CONFIGURE
        )
    )
    return [node, activate_after_configure, configure]


def launch_setup(context, *args, **kwargs):
    safety_gate_value = LaunchConfiguration("safety_gate").perform(context).strip().lower()
    if safety_gate_value not in ("true", "false"):
        raise RuntimeError(f"safety_gate must be 'true' or 'false', got '{safety_gate_value}'")
    parameter_files = build_parameter_files(
        LaunchConfiguration("robot_config"),
        LaunchConfiguration("robot_local_config").perform(context),
    )
    nodes = list(NAV_NODES)
    if safety_gate_value == "true":
        nodes.append(SAFETY_GATE_NODE)
    entities = []
    for package, executable, node_name in nodes:
        entities.extend(build_lifecycle_entities(package, executable, node_name, parameter_files))
    return entities


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_config", default_value="/config/robot.yaml"),
            DeclareLaunchArgument("robot_local_config", default_value=DEFAULT_ROBOT_LOCAL_CONFIG),
            DeclareLaunchArgument("safety_gate", default_value="true"),
            OpaqueFunction(function=launch_setup),
        ]
    )
