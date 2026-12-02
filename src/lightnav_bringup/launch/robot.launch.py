"""Start the lightnav nodes of the robot and drive every lifecycle node through configure -> activate.

The transitions are sent by `lifecycle_supervisor` (one process, started with the nodes), which reads each node's state
with get_state and retries. They are not driven by launch events: a launch that waits for the `transition_event`
message can miss it and leave a node inactive (Issue #82). The nodes are brought up in the order of NAV_NODES, with
safety_gate_node, the only node that publishes /cmd_vel, last.

Launch arguments:
  robot_config  YAML with the parameters of the nodes (the top-level keys are the node names below).
  robot_local_config
                YAML with the parameters tuned on site (default /config/robot.local.yaml, written by tsukuchalle_viewer).
                Read after robot_config, so its values win. A missing, empty or comment-only file is ignored. Only
                obstacle_monitor, controller_node, lightnav_mission and localization_node may appear in it (the same list
                as localization.launch.py: one file serves both, and a node ignores the sections of the others; never
                safety_gate_node, a wildcard, a namespace or another node), and every node needs a non-empty ros__parameters mapping of scalars or uniform arrays;
                anything else stops the launch with the file and the node named. The file is read once and the nodes get
                a copy of the checked bytes; its sha256 and parameter names are logged at INFO.
  safety_gate   "true" (default) also starts safety_gate_node, the only node of the stack that publishes /cmd_vel.
                "false" leaves it out: only for teaching drives (record_waypoints with the gamepad), never for
                following waypoints.
"""

import atexit
import hashlib
import math
import shutil
import tempfile
from pathlib import Path
from typing import NamedTuple

import launch.logging
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.descriptions import ParameterFile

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


def select_nav_nodes(is_safety_gate_enabled):
    """The nodes to start, in the order they are brought up: safety_gate_node, when enabled, is the last."""
    return (*NAV_NODES, SAFETY_GATE_NODE) if is_safety_gate_enabled else NAV_NODES


# The nodes of robot.local.yaml: the viewer's three (nav) and localization_node. The same list in both launch files, because one file
# serves both launches and rcl ignores the section of a node that is not in the process. safety_gate_node and the rest are not here.
ALLOWED_OVERLAY_NODE_NAMES = ("obstacle_monitor", "controller_node", "lightnav_mission", "localization_node")
PARAMETERS_KEY = "ros__parameters"
OVERLAY_LOGGER_NAME = "robot.launch"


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
    directory = tempfile.mkdtemp(prefix="lightnav_robot_local_")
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
    (lightnav_localization/launch/localization.launch.py has the same rule; the two packages do not depend on each other.)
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


def build_parameter_files(robot_config_path, local_config_path):
    """Parameter files of every node: robot.yaml first, then the on-site overlay (the later file wins)."""
    parameter_files = [ParameterFile(robot_config_path, allow_substs=False)]
    local_overlay = read_local_overlay(local_config_path)
    if local_overlay is not None:
        parameter_files.append(ParameterFile(local_overlay.applied_path, allow_substs=False))
    return parameter_files


def build_lifecycle_node(package, executable, node_name, parameter_files):
    return LifecycleNode(
        package=package,
        executable=executable,
        name=node_name,
        namespace="",
        output="screen",
        parameters=parameter_files,
    )


def build_lifecycle_supervisor(node_names):
    """Configures and activates `node_names` in this order, then exits (exit code 0: all active, 1: a node failed)."""
    return Node(
        package="lightnav_bringup",
        executable="lifecycle_supervisor",
        name="lightnav_lifecycle_supervisor",
        output="screen",
        parameters=[{"node_names": list(node_names)}],
    )


def launch_setup(context, *args, **kwargs):
    safety_gate_value = LaunchConfiguration("safety_gate").perform(context).strip().lower()
    if safety_gate_value not in ("true", "false"):
        raise RuntimeError(f"safety_gate must be 'true' or 'false', got '{safety_gate_value}'")
    parameter_files = build_parameter_files(
        LaunchConfiguration("robot_config"),
        LaunchConfiguration("robot_local_config").perform(context),
    )
    nodes = select_nav_nodes(is_safety_gate_enabled=safety_gate_value == "true")
    lifecycle_nodes = [
        build_lifecycle_node(package, executable, node_name, parameter_files) for package, executable, node_name in nodes
    ]
    supervisor = build_lifecycle_supervisor(node_name for _, _, node_name in nodes)
    return [*lifecycle_nodes, supervisor]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_config", default_value="/config/robot.yaml"),
            DeclareLaunchArgument("robot_local_config", default_value=DEFAULT_ROBOT_LOCAL_CONFIG),
            DeclareLaunchArgument("safety_gate", default_value="true"),
            OpaqueFunction(function=launch_setup),
        ]
    )
