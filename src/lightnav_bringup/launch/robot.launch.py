"""Start the lightnav nodes of the robot and drive every lifecycle node through configure -> activate.

The transitions are sent by `lifecycle_supervisor` (one process, started with the nodes), which reads each node's state
with get_state and retries. They are not driven by launch events: a launch that waits for the `transition_event`
message can miss it and leave a node inactive (Issue #82). The nodes are brought up in the order of NAV_NODES, with
safety_gate_node, the only node that publishes /cmd_vel, last.

Launch arguments:
  robot_config  YAML with the parameters of the nodes (the top-level keys are the node names below).
  safety_gate   "true" (default) also starts safety_gate_node, the only node of the stack that publishes /cmd_vel.
                "false" leaves it out: only for teaching drives (record_waypoints with the gamepad), never for
                following waypoints.
"""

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


def select_nav_nodes(is_safety_gate_enabled):
    """The nodes to start, in the order they are brought up: safety_gate_node, when enabled, is the last."""
    return (*NAV_NODES, SAFETY_GATE_NODE) if is_safety_gate_enabled else NAV_NODES


def build_lifecycle_node(package, executable, node_name, robot_config):
    return LifecycleNode(
        package=package,
        executable=executable,
        name=node_name,
        namespace="",
        output="screen",
        parameters=[robot_config],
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
    robot_config = ParameterFile(LaunchConfiguration("robot_config"), allow_substs=False)
    nodes = select_nav_nodes(is_safety_gate_enabled=safety_gate_value == "true")
    lifecycle_nodes = [
        build_lifecycle_node(package, executable, node_name, robot_config) for package, executable, node_name in nodes
    ]
    supervisor = build_lifecycle_supervisor(node_name for _, _, node_name in nodes)
    return [*lifecycle_nodes, supervisor]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_config", default_value="/config/robot.yaml"),
            DeclareLaunchArgument("safety_gate", default_value="true"),
            OpaqueFunction(function=launch_setup),
        ]
    )
