"""robot.launch.py drives the lifecycle through lifecycle_supervisor, not through launch events (Issue #82).

An `OnStateTransition` handler waits for the `transition_event` message, which a late subscription can miss, so the launch
must not register one. These checks read the launch file's functions; no node is started.
"""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch_ros.actions import LifecycleNode, Node

LAUNCH_FILE_PATH = Path(__file__).resolve().parents[1] / "launch" / "robot.launch.py"
ROBOT_CONFIG_PATH = Path(__file__).resolve().parents[3] / "docker" / "config" / "robot.yaml"
NAV_NODE_NAMES = ("obstacle_monitor", "pose_adapter_node", "planner_node", "lightnav_mission", "controller_node")


@pytest.fixture(scope="module")
def robot_launch():
    spec = importlib.util.spec_from_file_location("robot_launch_under_test", LAUNCH_FILE_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_context(safety_gate, robot_local_config=""):
    """An empty robot_local_config is "no site overlay": nothing is read from /config/robot.local.yaml of the machine."""
    context = LaunchContext()
    context.launch_configurations["safety_gate"] = safety_gate
    context.launch_configurations["robot_config"] = str(ROBOT_CONFIG_PATH)
    context.launch_configurations["robot_local_config"] = str(robot_local_config)
    return context


def test_safety_gate_is_brought_up_last(robot_launch):
    node_names = tuple(node_name for _, _, node_name in robot_launch.select_nav_nodes(is_safety_gate_enabled=True))

    assert node_names == (*NAV_NODE_NAMES, "safety_gate_node")


def test_safety_gate_is_left_out_when_disabled(robot_launch):
    node_names = tuple(node_name for _, _, node_name in robot_launch.select_nav_nodes(is_safety_gate_enabled=False))

    assert node_names == NAV_NODE_NAMES


@pytest.mark.parametrize("safety_gate, lifecycle_node_count", [("true", 6), ("false", 5), (" True ", 6)])
def test_entities_are_the_lifecycle_nodes_and_one_supervisor_and_no_event_handler(
    robot_launch, safety_gate, lifecycle_node_count
):
    entities = robot_launch.launch_setup(make_context(safety_gate))

    lifecycle_nodes = [entity for entity in entities if isinstance(entity, LifecycleNode)]
    supervisors = [entity for entity in entities if isinstance(entity, Node) and not isinstance(entity, LifecycleNode)]
    assert len(lifecycle_nodes) == lifecycle_node_count
    assert len(supervisors) == 1
    assert supervisors[0].node_package == "lightnav_bringup"
    assert supervisors[0].node_executable == "lifecycle_supervisor"
    # Nothing else: no RegisterEventHandler (OnStateTransition) and no EmitEvent (ChangeState).
    assert len(entities) == lifecycle_node_count + 1
    assert entities[-1] is supervisors[0]


def test_site_overlay_reaches_every_lifecycle_node_and_the_supervisor_is_still_started(
    robot_launch, tmp_path, monkeypatch
):
    parameter_files_by_node_name = {}

    class RecordingLifecycleNode(LifecycleNode):
        def __init__(self, *, name, parameters, **keyword_arguments):
            parameter_files_by_node_name[name] = parameters
            super().__init__(name=name, parameters=parameters, **keyword_arguments)

    monkeypatch.setattr(robot_launch, "LifecycleNode", RecordingLifecycleNode)
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text("controller_node:\n  ros__parameters:\n    v_max: 0.25\n", encoding="utf-8")

    entities = robot_launch.launch_setup(make_context("true", overlay_path))

    supervisors = [entity for entity in entities if isinstance(entity, Node) and not isinstance(entity, LifecycleNode)]
    assert len(supervisors) == 1
    assert len(entities) == len(parameter_files_by_node_name) + 1
    assert tuple(parameter_files_by_node_name) == (*NAV_NODE_NAMES, "safety_gate_node")
    for parameter_files in parameter_files_by_node_name.values():
        # robot.yaml first, then the checked copy of the overlay (the later file wins).
        assert len(parameter_files) == 2


def test_invalid_safety_gate_value_is_refused(robot_launch):
    with pytest.raises(RuntimeError, match="safety_gate must be 'true' or 'false'"):
        robot_launch.launch_setup(make_context("yes"))
