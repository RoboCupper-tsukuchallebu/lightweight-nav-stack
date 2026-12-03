"""gamepad_mission_buttons.launch.py and the compose service that runs it. No node is started here."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from launch_ros.actions import Node
from ros2launch.api.api import parse_launch_arguments

LAUNCH_FILE_PATH = Path(__file__).resolve().parents[1] / "launch" / "gamepad_mission_buttons.launch.py"
COMPOSE_FILE_PATH = Path(__file__).resolve().parents[3] / "docker" / "compose.yaml"
COMPOSE_SERVICE_NAME = "gamepad-mission-buttons"


@pytest.fixture
def gamepad_mission_buttons_launch():
    specification = importlib.util.spec_from_file_location(
        "gamepad_mission_buttons_launch_under_test", LAUNCH_FILE_PATH)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def test_starts_the_gamepad_mission_buttons_executable_of_lightnav_mission_without_parameters(
        gamepad_mission_buttons_launch, monkeypatch):
    collected = {}

    class RecordingNode(Node):
        def __init__(self, **keyword_arguments):
            collected.update(keyword_arguments)
            super().__init__(**keyword_arguments)

    monkeypatch.setattr(gamepad_mission_buttons_launch, "Node", RecordingNode)
    entities = gamepad_mission_buttons_launch.generate_launch_description().entities

    assert len(entities) == 1
    assert collected["package"] == "lightnav_mission"
    assert collected["executable"] == "gamepad_mission_buttons"
    assert collected["name"] == "gamepad_mission_buttons"
    assert "parameters" not in collected  # the node's own defaults: Y = 3, X = 2


def read_compose_service():
    return yaml.safe_load(COMPOSE_FILE_PATH.read_text())["services"][COMPOSE_SERVICE_NAME]


def test_compose_runs_the_launch_file_with_ros2_launch_and_stops_it_with_sigint():
    service = read_compose_service()

    assert service["command"] == ["ros2", "launch", "lightnav_mission", "gamepad_mission_buttons.launch.py"]
    assert service["stop_signal"] == "SIGINT"
    assert list(parse_launch_arguments(service["command"][4:])) == []
    assert LAUNCH_FILE_PATH.is_file()


def test_compose_service_shares_the_common_ros_settings_and_mounts_nothing():
    compose_text = COMPOSE_FILE_PATH.read_text()
    service = read_compose_service()

    assert f"  {COMPOSE_SERVICE_NAME}:\n    <<: *ros-common\n" in compose_text
    assert service["network_mode"] == "host" and service["ipc"] == "host" and service["pid"] == "host"
    assert "volumes" not in service


DDS_PROFILE_CONTAINER_PATH = "/fastdds_profiles.xml"
FIELD_OVERRIDE_PATHS = sorted((COMPOSE_FILE_PATH.parent / "config" / "field").glob("*/compose.override.yaml"))


def dds_profile_mounts(service):
    return {volume for volume in (service or {}).get("volumes", []) if volume.split(":")[1] == DDS_PROFILE_CONTAINER_PATH}


def test_there_is_a_field_override_to_check():
    assert FIELD_OVERRIDE_PATHS


@pytest.mark.parametrize("override_path", FIELD_OVERRIDE_PATHS, ids=lambda path: path.parent.name)
def test_a_field_override_that_replaces_the_dds_profile_of_nav_also_replaces_it_for_the_buttons(override_path):
    """profile が nav と違うと mission のサービスが見えず、Y（一時停止）と X が unavailable になるだけ。"""
    services = yaml.safe_load(override_path.read_text())["services"]
    nav_mounts = dds_profile_mounts(services.get("nav"))
    if not nav_mounts:
        pytest.skip("this override keeps the default DDS profile")
    assert dds_profile_mounts(services.get(COMPOSE_SERVICE_NAME)) == nav_mounts
