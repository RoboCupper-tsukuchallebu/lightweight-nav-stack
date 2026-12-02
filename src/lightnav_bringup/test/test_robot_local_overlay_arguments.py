"""The structure of what robot.launch.py passes to every node: robot.yaml first, then robot.local.yaml when it exists.

No node is started here (test_robot_launch_local_overlay.py checks that an overlaid value reaches a running node).
Later parameter files win in ROS 2, so the order of the list is the whole contract.
"""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch_ros.actions import LifecycleNode

LAUNCH_FILE_PATH = Path(__file__).resolve().parents[1] / "launch" / "robot.launch.py"
EXPECTED_NODE_NAMES = (
    "obstacle_monitor",
    "pose_adapter_node",
    "planner_node",
    "lightnav_mission",
    "controller_node",
    "safety_gate_node",
)
VALID_OVERLAY = "controller_node:\n  ros__parameters:\n    v_max: 0.25\n"


def load_robot_launch_module():
    specification = importlib.util.spec_from_file_location("robot_launch_under_test", LAUNCH_FILE_PATH)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


@pytest.fixture
def robot_launch():
    return load_robot_launch_module()


@pytest.fixture
def robot_config_path(tmp_path):
    path = tmp_path / "robot.yaml"
    path.write_text("controller_node:\n  ros__parameters:\n    v_max: 0.3\n", encoding="utf-8")
    return path


def collect_node_parameters(robot_launch, monkeypatch, launch_configurations):
    """Run launch_setup and return {node name: [evaluated parameter file paths]} of the nodes it creates."""
    collected = {}

    class RecordingLifecycleNode(LifecycleNode):
        def __init__(self, *, name, parameters, **keyword_arguments):
            collected[name] = parameters
            super().__init__(name=name, parameters=parameters, **keyword_arguments)

    monkeypatch.setattr(robot_launch, "LifecycleNode", RecordingLifecycleNode)
    context = LaunchContext()
    context.launch_configurations.update(launch_configurations)
    robot_launch.launch_setup(context)
    return {
        name: [parameter_file.evaluate(context) for parameter_file in parameter_files]
        for name, parameter_files in collected.items()
    }


def test_overlay_is_passed_after_robot_config_to_every_node(robot_launch, robot_config_path, tmp_path, monkeypatch):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(VALID_OVERLAY, encoding="utf-8")

    node_parameters = collect_node_parameters(
        robot_launch,
        monkeypatch,
        {
            "robot_config": str(robot_config_path),
            "robot_local_config": str(overlay_path),
            "safety_gate": "true",
        },
    )

    assert set(node_parameters) == set(EXPECTED_NODE_NAMES)
    for name, parameter_files in node_parameters.items():
        assert parameter_files == [robot_config_path, overlay_path], name


@pytest.mark.parametrize(
    "overlay_content",
    [
        pytest.param(None, id="missing"),
        pytest.param("", id="empty"),
        pytest.param("# nothing tuned on site yet\n", id="comments-only"),
        pytest.param("\n\n", id="blank-lines"),
    ],
)
def test_missing_or_contentless_overlay_leaves_only_robot_config(
    robot_launch, robot_config_path, tmp_path, monkeypatch, overlay_content
):
    overlay_path = tmp_path / "robot.local.yaml"
    if overlay_content is not None:
        overlay_path.write_text(overlay_content, encoding="utf-8")

    node_parameters = collect_node_parameters(
        robot_launch,
        monkeypatch,
        {
            "robot_config": str(robot_config_path),
            "robot_local_config": str(overlay_path),
            "safety_gate": "true",
        },
    )

    assert set(node_parameters) == set(EXPECTED_NODE_NAMES)
    for name, parameter_files in node_parameters.items():
        assert parameter_files == [robot_config_path], name


def test_overlay_that_is_a_directory_is_ignored(robot_launch, robot_config_path, tmp_path, monkeypatch):
    # What Docker creates in place of a missing bind-mount source.
    overlay_directory = tmp_path / "robot.local.yaml"
    overlay_directory.mkdir()

    node_parameters = collect_node_parameters(
        robot_launch,
        monkeypatch,
        {
            "robot_config": str(robot_config_path),
            "robot_local_config": str(overlay_directory),
            "safety_gate": "false",
        },
    )

    assert "safety_gate_node" not in node_parameters
    assert all(parameter_files == [robot_config_path] for parameter_files in node_parameters.values())


def test_overlay_that_is_not_valid_yaml_stops_the_launch(robot_launch, robot_config_path, tmp_path, monkeypatch):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text("controller_node: [unclosed\n", encoding="utf-8")

    with pytest.raises(RuntimeError, match="not valid YAML"):
        collect_node_parameters(
            robot_launch,
            monkeypatch,
            {
                "robot_config": str(robot_config_path),
                "robot_local_config": str(overlay_path),
                "safety_gate": "true",
            },
        )


def test_overlay_argument_defaults_to_the_container_path(robot_launch):
    assert robot_launch.DEFAULT_ROBOT_LOCAL_CONFIG == "/config/robot.local.yaml"
    declared_defaults = {
        entity.name: [str(part.text) for part in entity.default_value]
        for entity in robot_launch.generate_launch_description().entities
        if entity.__class__.__name__ == "DeclareLaunchArgument"
    }
    assert declared_defaults["robot_local_config"] == ["/config/robot.local.yaml"]
    assert declared_defaults["robot_config"] == ["/config/robot.yaml"]
