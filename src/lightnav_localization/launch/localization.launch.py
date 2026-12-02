"""Start localization_node and drive it through configure -> activate.

Launch arguments:
  mode        "localization" (default) or "mapping". Passed to the node's `mode` parameter.
  map_file    Prior map PCD. The node needs it in localization mode (here or in params_file); mapping ignores it.
  map_yaml    map.yaml of the prior map; without it GPS is disabled (localization mode).
  params_file Parameter file for localization_node (everything else is set there).
  local_params_file
              Parameters tuned on site (default /config/robot.local.yaml, written by tsukuchalle_viewer). Read after
              params_file (also when params_file is not robot.yaml), so its values win; mode, map_file and map_yaml
              of this launch file still win over it. A missing, empty or comment-only file is ignored.
"""

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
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
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

SUPPORTED_MODES = ("localization", "mapping")
DEFAULT_LOCAL_PARAMS_FILE = "/config/robot.local.yaml"


def find_local_overlay(local_params_path):
    """The path of the on-site overlay when it holds parameters, else None.

    The overlay is optional: no file, a directory (what Docker makes of a missing bind-mount source) and a file
    without any YAML content (empty, or comments only) all mean "nothing tuned on site". A file with content that
    is not valid YAML is an error: starting with half of the site values silently dropped would be worse.
    (lightnav_bringup/launch/robot.launch.py has the same rule; the two packages do not depend on each other.)
    """
    if not local_params_path:
        return None
    local_params = Path(local_params_path)
    if not local_params.is_file():
        return None
    try:
        content = yaml.safe_load(local_params.read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        raise RuntimeError(f"{local_params} is not valid YAML: {error}") from error
    return None if content is None else str(local_params)


def build_parameters(params_file, local_params_file, overrides):
    """Parameters of localization_node: params_file, then the on-site overlay, then the launch arguments (the later wins)."""
    parameters = [params_file]
    local_overlay = find_local_overlay(local_params_file)
    if local_overlay is not None:
        parameters.append(local_overlay)
    parameters.append(overrides)
    return parameters


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory("lightnav_localization")
    mode = LaunchConfiguration("mode")
    params_file = LaunchConfiguration("params_file")
    map_file = LaunchConfiguration("map_file")
    map_yaml = LaunchConfiguration("map_yaml")
    local_params_file = LaunchConfiguration("local_params_file")

    def launch_setup(context, *args, **kwargs):
        mode_value = mode.perform(context).strip()
        if mode_value not in SUPPORTED_MODES:
            raise RuntimeError(f"mode must be one of {SUPPORTED_MODES}, got '{mode_value}'")
        overrides = {"mode": mode_value}
        map_file_value = map_file.perform(context)
        if map_file_value:
            overrides["map_file"] = map_file_value
        map_yaml_value = map_yaml.perform(context)
        if map_yaml_value:
            overrides["map_yaml"] = map_yaml_value
        parameters = build_parameters(
            params_file.perform(context), local_params_file.perform(context), overrides
        )

        localization_node = LifecycleNode(
            package="lightnav_localization",
            executable="localization_node",
            name="localization_node",
            namespace="",
            output="screen",
            parameters=parameters,
        )
        configure = EmitEvent(
            event=ChangeState(
                lifecycle_node_matcher=matches_action(localization_node),
                transition_id=Transition.TRANSITION_CONFIGURE,
            )
        )
        activate_after_configure = RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=localization_node,
                goal_state="inactive",
                entities=[
                    EmitEvent(
                        event=ChangeState(
                            lifecycle_node_matcher=matches_action(localization_node),
                            transition_id=Transition.TRANSITION_ACTIVATE,
                        )
                    )
                ],
            )
        )
        return [localization_node, activate_after_configure, configure]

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
            DeclareLaunchArgument(
                "local_params_file",
                default_value=DEFAULT_LOCAL_PARAMS_FILE,
                description="Parameters tuned on site, read after params_file; ignored when missing or empty",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
