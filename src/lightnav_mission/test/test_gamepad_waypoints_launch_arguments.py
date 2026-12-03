"""The parameters gamepad_waypoints.launch.py passes to the gamepad_waypoints node. No node is started here.

It also checks that the arguments compose gives `ros2 launch` are accepted by the CLI's own parser (`parse_launch_arguments`), which
refuses `resume_file:=` (nothing after the colon) before the launch file is read.
"""

import importlib.util
import re
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from ros2launch.api.api import parse_launch_arguments

LAUNCH_FILE_PATH = Path(__file__).resolve().parents[1] / "launch" / "gamepad_waypoints.launch.py"
COMPOSE_FILE_PATH = Path(__file__).resolve().parents[3] / "docker" / "compose.yaml"
COMPOSE_SERVICE_NAME = "gamepad-waypoints"
COMPOSE_VARIABLE_PATTERN = re.compile(r"\$\{(?P<name>[A-Za-z_][A-Za-z0-9_]*):-(?P<default>[^}]*)\}")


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
    assert declared_names["resume_file"][0].text == "none"


def test_starts_the_gamepad_waypoints_executable_of_lightnav_mission(gamepad_waypoints_launch, monkeypatch):
    node_arguments = collect_node_arguments(
        gamepad_waypoints_launch, monkeypatch, {"output_directory": "/data/waypoints", "resume_file": ""}
    )

    assert node_arguments["package"] == "lightnav_mission"
    assert node_arguments["executable"] == "gamepad_waypoints"
    assert node_arguments["name"] == "gamepad_waypoints"


def test_passes_output_directory_and_leaves_resume_file_out_when_it_is_none(gamepad_waypoints_launch, monkeypatch):
    node_arguments = collect_node_arguments(
        gamepad_waypoints_launch, monkeypatch, {"output_directory": "/tmp/waypoints", "resume_file": "none"}
    )

    assert node_arguments["parameters"] == [{"output_directory": "/tmp/waypoints"}]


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


def read_compose_launch_arguments(environment):
    """The `<name>:=<value>` words after the launch file in compose's gamepad-waypoints command, with `${NAME:-default}` filled in
    like `docker compose config` does (the default is used when NAME is unset or empty)."""
    compose = yaml.safe_load(COMPOSE_FILE_PATH.read_text())
    command = compose["services"][COMPOSE_SERVICE_NAME]["command"]
    assert command[:4] == ["ros2", "launch", "lightnav_mission", "gamepad_waypoints.launch.py"]

    def fill_in(match):
        return environment.get(match["name"]) or match["default"]

    return [COMPOSE_VARIABLE_PATTERN.sub(fill_in, word) for word in command[4:]]


def test_compose_command_is_accepted_by_ros2_launch_and_starts_a_new_file_by_default(gamepad_waypoints_launch, monkeypatch):
    for resume_file_variable in ({}, {"LIGHTNAV_GAMEPAD_RESUME_FILE": ""}):
        launch_arguments = read_compose_launch_arguments(resume_file_variable)
        assert "resume_file:=none" in launch_arguments

        parsed_arguments = dict(parse_launch_arguments(launch_arguments))
        node_arguments = collect_node_arguments(gamepad_waypoints_launch, monkeypatch, parsed_arguments)

        assert node_arguments["parameters"] == [{"output_directory": "/data/waypoints"}]


def test_compose_command_passes_the_resume_file_of_the_environment(gamepad_waypoints_launch, monkeypatch):
    resume_file = "/data/waypoints/gamepad_20261203T010203Z.yaml"
    launch_arguments = read_compose_launch_arguments({"LIGHTNAV_GAMEPAD_RESUME_FILE": resume_file})

    parsed_arguments = dict(parse_launch_arguments(launch_arguments))
    node_arguments = collect_node_arguments(gamepad_waypoints_launch, monkeypatch, parsed_arguments)

    assert node_arguments["parameters"] == [{"output_directory": "/data/waypoints", "resume_file": resume_file}]


def test_ros2_launch_refuses_an_empty_value_after_the_colon():
    """Why compose uses a sentinel: this is the failure the sentinel avoids (rc=1 before the launch file is read)."""
    with pytest.raises(RuntimeError, match="malformed launch argument"):
        parse_launch_arguments(["resume_file:="])
