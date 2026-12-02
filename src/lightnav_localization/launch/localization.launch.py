"""Start localization_node and drive it through configure -> activate.

The transitions are sent by `lifecycle_supervisor` of lightnav_bringup (one process, started with the node), which reads
the node's state with get_state and retries. They are not driven by launch events: a launch that waits for the
`transition_event` message can miss it and leave the node inactive (Issue #82). The supervisor runs once and does not
watch: a node stopped afterwards (deactivate, which saves the map in mapping mode) stays inactive.

Launch arguments:
  mode        "localization" (default) or "mapping". Passed to the node's `mode` parameter.
  map_file    Prior map PCD. The node needs it in localization mode (here or in params_file); mapping ignores it.
  map_yaml    map.yaml of the prior map; without it GPS is disabled (localization mode).
  params_file Parameter file for localization_node (everything else is set there).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node

SUPPORTED_MODES = ("localization", "mapping")
NODE_NAME = "localization_node"


def launch_setup(context, *args, **kwargs):
    parameters = [LaunchConfiguration("params_file").perform(context)]
    mode_value = LaunchConfiguration("mode").perform(context).strip()
    if mode_value not in SUPPORTED_MODES:
        raise RuntimeError(f"mode must be one of {SUPPORTED_MODES}, got '{mode_value}'")
    overrides = {"mode": mode_value}
    map_file_value = LaunchConfiguration("map_file").perform(context)
    if map_file_value:
        overrides["map_file"] = map_file_value
    map_yaml_value = LaunchConfiguration("map_yaml").perform(context)
    if map_yaml_value:
        overrides["map_yaml"] = map_yaml_value
    parameters.append(overrides)

    localization_node = LifecycleNode(
        package="lightnav_localization",
        executable="localization_node",
        name=NODE_NAME,
        namespace="",
        output="screen",
        parameters=parameters,
    )
    # Exit code 0: the node is active, 1: it is not (ERROR log with its last state). See lightnav_bringup/README.md.
    supervisor = Node(
        package="lightnav_bringup",
        executable="lifecycle_supervisor",
        name="localization_lifecycle_supervisor",
        output="screen",
        parameters=[{"node_names": [NODE_NAME]}],
    )
    return [localization_node, supervisor]


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory("lightnav_localization")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="localization",
                description="localization | mapping (mapping does not need map_file)",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(package_share, "config", "localization.yaml"),
                description="Parameter file for localization_node",
            ),
            DeclareLaunchArgument(
                "map_file",
                default_value="",
                description="Absolute path to the prior map PCD (required in localization mode)",
            ),
            DeclareLaunchArgument(
                "map_yaml",
                default_value="",
                description="Absolute path to map.yaml; without it GPS is disabled",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
