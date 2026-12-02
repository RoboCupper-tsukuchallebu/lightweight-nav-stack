"""Start localization_node and drive it through configure -> activate.

Launch arguments:
  mode        "localization" (default) or "mapping". Passed to the node's `mode` parameter.
  map_file    Prior map PCD. The node needs it in localization mode (here or in params_file); mapping ignores it.
  map_yaml    map.yaml of the prior map; without it GPS is disabled (localization mode).
  params_file Parameter file for localization_node (everything else is set there).
  local_params_file
              Parameters tuned on site (default /config/robot.local.yaml, written by tsukuchalle_viewer). Read after
              params_file (also when params_file is not robot.yaml), so its values win; mode, map_file and map_yaml
              of this launch file still win over it. A missing, empty or comment-only file is ignored. Only obstacle_monitor,
              controller_node, lightnav_mission and localization_node may appear in it (the same list as robot.launch.py: one
              file serves both, and a node ignores the sections of the others; never safety_gate_node, a wildcard, a
              namespace or another node; every node needs a non-empty ros__parameters mapping of scalars or uniform arrays);
              anything else stops the launch with the file and the node named. The file is read once and the node gets
              a copy of the checked bytes; its sha256 and parameter names are logged at INFO.
"""

import atexit
import hashlib
import math
import os
import shutil
import tempfile
from pathlib import Path
from typing import NamedTuple

import launch.logging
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


# The nodes of robot.local.yaml: the viewer's three (nav) and localization_node. The same list in both launch files, because one file
# serves both launches and rcl ignores the section of a node that is not in the process. safety_gate_node and the rest are not here.
ALLOWED_OVERLAY_NODE_NAMES = ("obstacle_monitor", "controller_node", "lightnav_mission", "localization_node")
PARAMETERS_KEY = "ros__parameters"
OVERLAY_LOGGER_NAME = "localization.launch"


class LocalOverlay(NamedTuple):
    applied_path: str  # the copy every node reads: the bytes that were checked, not the file that may change meanwhile
    source_path: str
    sha256: str
    parameter_names: tuple  # "node.parameter", for the log


# What rcl reads as a bool from a plain scalar, besides true/false. PyYAML reads some of these as strings (y, n), rcl does not.
BOOLEAN_LIKE_WORDS = frozenset({"y", "n", "yes", "no", "on", "off", "true", "false"})


def is_string_that_rcl_could_read_differently(text):
    """A string that rcl may turn into a bool or a number although PyYAML kept it a string (y, 1e3, inf, Infinity, nan, 0x10).

    The check does not look at quotes: such a string is rejected even when it is quoted, which is simpler than
    reproducing both parsers. No parameter the overlay may set needs one.
    """
    stripped = text.strip()
    if stripped.lower() in BOOLEAN_LIKE_WORDS:
        return True
    for convert in (float, lambda candidate: int(candidate, 0)):
        try:
            convert(stripped)
        except ValueError:
            continue
        return True
    return False


def is_scalar_parameter_value(value):
    if isinstance(value, float):
        return math.isfinite(value)
    if isinstance(value, str):
        return not is_string_that_rcl_could_read_differently(value)
    return isinstance(value, (bool, int))


def is_valid_parameter_value(value):
    """A scalar, or a non-empty array of scalars that all have the same type (what rcl can read)."""
    if isinstance(value, list):
        return (
            len(value) > 0
            and all(is_scalar_parameter_value(item) for item in value)
            and len({type(item) for item in value}) == 1
        )
    return is_scalar_parameter_value(value)


def check_overlay_shape(source_path, content):
    """Return the "node.parameter" names of a well-formed overlay, else raise RuntimeError naming the file and the problem.

    Well-formed: a mapping of node name -> {ros__parameters: non-empty mapping of name -> valid value}, and only the
    nodes in ALLOWED_OVERLAY_NODE_NAMES. Everything else (safety_gate_node and its ceilings, wildcards such as /**,
    nodes the viewer does not tune, namespaced names) must go through robot.yaml and a PR, so a file on the robot cannot lift a limit.
    """
    if not isinstance(content, dict):
        raise RuntimeError(f"{source_path}: the top level must be a mapping of node name to parameters")  # noqa: TRY004 (one error type for the launch)
    parameter_names = []
    for node_name, node_content in content.items():
        if node_name not in ALLOWED_OVERLAY_NODE_NAMES:
            raise RuntimeError(
                f"{source_path}: node '{node_name}' is not allowed in the overlay "
                f"(allowed: {', '.join(ALLOWED_OVERLAY_NODE_NAMES)})"
            )
        parameters = node_content.get(PARAMETERS_KEY) if isinstance(node_content, dict) else None
        if not isinstance(parameters, dict) or not parameters:
            raise RuntimeError(f"{source_path}: node '{node_name}' needs a non-empty '{PARAMETERS_KEY}' mapping")
        for parameter_name, value in parameters.items():
            if not isinstance(parameter_name, str) or not is_valid_parameter_value(value):
                raise RuntimeError(
                    f"{source_path}: node '{node_name}' parameter '{parameter_name}' must be a finite scalar "
                    "or a non-empty array of one type (a string that reads as a bool or a number is refused)"
                )
            parameter_names.append(f"{node_name}.{parameter_name}")
    return tuple(parameter_names)


def write_applied_copy(raw_bytes):
    directory = tempfile.mkdtemp(prefix="lightnav_localization_local_")
    atexit.register(shutil.rmtree, directory, ignore_errors=True)
    applied_path = Path(directory) / "robot.local.yaml"
    applied_path.write_bytes(raw_bytes)
    return str(applied_path)


def read_local_overlay(local_config_path):
    """The checked overlay, or None when there is nothing to apply.

    The overlay is optional: no file, a directory (what Docker makes of a missing bind-mount source) and a file
    without any YAML content (empty, or comments only) all mean "nothing tuned on site". Anything else must be
    readable, valid YAML of the shape check_overlay_shape accepts, or the launch stops: starting with half of the
    site values silently dropped would be worse. The file is read once; the nodes get a copy of exactly these bytes.
    (lightnav_bringup/launch/robot.launch.py has the same rule; the two packages do not depend on each other.)
    """
    if not local_config_path:
        return None
    source = Path(local_config_path)
    if not source.is_file():
        return None
    try:
        raw_bytes = source.read_bytes()
        content = yaml.safe_load(raw_bytes.decode("utf-8"))
    except OSError as error:
        raise RuntimeError(f"{source} cannot be read: {error}") from error
    except (UnicodeDecodeError, yaml.YAMLError) as error:
        raise RuntimeError(f"{source} is not valid YAML: {error}") from error
    if content is None:
        return None
    parameter_names = check_overlay_shape(source, content)
    overlay = LocalOverlay(
        applied_path=write_applied_copy(raw_bytes),
        source_path=str(source),
        sha256=hashlib.sha256(raw_bytes).hexdigest(),
        parameter_names=parameter_names,
    )
    launch.logging.get_logger(OVERLAY_LOGGER_NAME).info(
        f"applied {overlay.source_path} sha256={overlay.sha256} parameters: {', '.join(parameter_names)}"
    )
    return overlay


def build_parameters(params_file, local_params_file, overrides):
    """Parameters of localization_node: params_file, then the on-site overlay, then the launch arguments (the later wins)."""
    parameters = [params_file]
    local_overlay = read_local_overlay(local_params_file)
    if local_overlay is not None:
        parameters.append(local_overlay.applied_path)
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
