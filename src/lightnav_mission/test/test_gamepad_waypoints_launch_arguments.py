"""The parameters gamepad_waypoints.launch.py passes to the gamepad_waypoints node. No node is started here."""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

LAUNCH_FILE_PATH = Path(__file__).resolve().parents[1] / "launch" / "gamepad_waypoints.launch.py"


@pytest.fixture
def gamepad_waypoints_launch():
    specification = importlib.util.spec_from_file_location("gamepad_waypoints_launch_under_test", LAUNCH_FILE_PATH)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def collect_node_arguments(gamepad_waypoints_launch, monkeypatch, launch_configurations):
    """Run the launch description's launch_setup and return the keyword arguments given to the Node."""
    collected = {}

    class RecordingNode(Node):
        def __init__(self, **keyword_arguments):
            collected.update(keyword_arguments)
            super().__init__(**keyword_arguments)

    monkeypatch.setattr(gamepad_waypoints_launch, "Node", RecordingNode)
    context = LaunchContext()
    context.launch_configurations.update(launch_configurations)
    launch_setup_actions = [
        entity for entity in gamepad_waypoints_launch.generate_launch_description().entities
        if isinstance(entity, OpaqueFunction)
    ]
    assert len(launch_setup_actions) == 1
    launch_setup_actions[0].execute(context)
    return collected


def test_declares_output_directory_and_resume_file_with_defaults(gamepad_waypoints_launch):
    entities = gamepad_waypoints_launch.generate_launch_description().entities

    declared_names = {
        entity.name: entity.default_value for entity in entities if isinstance(entity, DeclareLaunchArgument)
    }

    assert set(declared_names) == {"output_directory", "resume_file"}
    assert declared_names["output_directory"][0].text == "/data/waypoints"
    assert declared_names["resume_file"][0].text == ""


def test_starts_the_gamepad_waypoints_executable_of_lightnav_mission(gamepad_waypoints_launch, monkeypatch):
    node_arguments = collect_node_arguments(
        gamepad_waypoints_launch, monkeypatch, {"output_directory": "/data/waypoints", "resume_file": ""}
    )

    assert node_arguments["package"] == "lightnav_mission"
    assert node_arguments["executable"] == "gamepad_waypoints"
    assert node_arguments["name"] == "gamepad_waypoints"


def test_passes_output_directory_and_leaves_resume_file_out_when_it_is_empty(gamepad_waypoints_launch, monkeypatch):
    node_arguments = collect_node_arguments(
        gamepad_waypoints_launch, monkeypatch, {"output_directory": "/tmp/waypoints", "resume_file": ""}
    )

    assert node_arguments["parameters"] == [{"output_directory": "/tmp/waypoints"}]


def test_passes_resume_file_when_it_is_given(gamepad_waypoints_launch, monkeypatch):
    resume_file = "/data/waypoints/gamepad_20261203T010203Z.yaml"

    node_arguments = collect_node_arguments(
        gamepad_waypoints_launch, monkeypatch, {"output_directory": "/data/waypoints", "resume_file": resume_file}
    )

    assert node_arguments["parameters"] == [{"output_directory": "/data/waypoints", "resume_file": resume_file}]
