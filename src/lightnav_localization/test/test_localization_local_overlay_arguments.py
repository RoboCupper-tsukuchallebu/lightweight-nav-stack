"""The structure of the parameters localization.launch.py passes to localization_node.

Order (the later one wins in ROS 2): params_file, then robot.local.yaml (site tuning written by tsukuchalle_viewer)
when it holds parameters, then the launch arguments mode / map_file / map_yaml. No node is started here.
"""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import OpaqueFunction
from launch_ros.actions import LifecycleNode

LAUNCH_FILE_PATH = Path(__file__).resolve().parents[1] / "launch" / "localization.launch.py"
VALID_OVERLAY = "localization_node:\n  ros__parameters:\n    gps_min_interval_s: 2.0\n"


@pytest.fixture
def localization_launch(tmp_path, monkeypatch):
    specification = importlib.util.spec_from_file_location("localization_launch_under_test", LAUNCH_FILE_PATH)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    # The launch description looks up the installed share directory only for the default params_file.
    monkeypatch.setattr(module, "get_package_share_directory", lambda package_name: str(tmp_path))
    return module


@pytest.fixture
def params_file_path(tmp_path):
    path = tmp_path / "localization_indoor.yaml"
    path.write_text("localization_node:\n  ros__parameters:\n    gps_min_interval_s: 1.0\n", encoding="utf-8")
    return path


def collect_node_parameters(localization_launch, monkeypatch, launch_configurations):
    """Run the launch description's launch_setup and return the parameters list of localization_node."""
    collected = {}

    class RecordingLifecycleNode(LifecycleNode):
        def __init__(self, *, parameters, **keyword_arguments):
            collected["parameters"] = parameters
            super().__init__(parameters=parameters, **keyword_arguments)

    monkeypatch.setattr(localization_launch, "LifecycleNode", RecordingLifecycleNode)
    context = LaunchContext()
    context.launch_configurations.update(launch_configurations)
    launch_setup_actions = [
        entity for entity in localization_launch.generate_launch_description().entities
        if isinstance(entity, OpaqueFunction)
    ]
    assert len(launch_setup_actions) == 1
    launch_setup_actions[0].execute(context)
    return collected["parameters"]


def build_launch_configurations(params_file_path, local_params_path, mode="localization"):
    return {
        "mode": mode,
        "params_file": str(params_file_path),
        "map_file": "/data/map/map.pcd",
        "map_yaml": "/data/map/map.yaml",
        "local_params_file": str(local_params_path),
    }


def test_overlay_comes_after_params_file_and_before_the_launch_arguments(
    localization_launch, params_file_path, tmp_path, monkeypatch
):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(VALID_OVERLAY, encoding="utf-8")

    parameters = collect_node_parameters(
        localization_launch, monkeypatch, build_launch_configurations(params_file_path, overlay_path, mode="mapping")
    )

    assert parameters == [
        str(params_file_path),
        str(overlay_path),
        {"mode": "mapping", "map_file": "/data/map/map.pcd", "map_yaml": "/data/map/map.yaml"},
    ]


@pytest.mark.parametrize(
    "overlay_content",
    [
        pytest.param(None, id="missing"),
        pytest.param("", id="empty"),
        pytest.param("# nothing tuned on site yet\n", id="comments-only"),
    ],
)
def test_missing_or_contentless_overlay_leaves_the_parameters_as_before(
    localization_launch, params_file_path, tmp_path, monkeypatch, overlay_content
):
    overlay_path = tmp_path / "robot.local.yaml"
    if overlay_content is not None:
        overlay_path.write_text(overlay_content, encoding="utf-8")

    parameters = collect_node_parameters(
        localization_launch, monkeypatch, build_launch_configurations(params_file_path, overlay_path)
    )

    assert parameters == [
        str(params_file_path),
        {"mode": "localization", "map_file": "/data/map/map.pcd", "map_yaml": "/data/map/map.yaml"},
    ]


def test_overlay_that_is_not_valid_yaml_stops_the_launch(localization_launch, params_file_path, tmp_path, monkeypatch):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text("localization_node: [unclosed\n", encoding="utf-8")

    with pytest.raises(RuntimeError, match="not valid YAML"):
        collect_node_parameters(
            localization_launch, monkeypatch, build_launch_configurations(params_file_path, overlay_path)
        )


def test_overlay_argument_defaults_to_the_container_path(localization_launch):
    assert localization_launch.DEFAULT_LOCAL_PARAMS_FILE == "/config/robot.local.yaml"
    declared_defaults = {
        entity.name: "".join(str(part.text) for part in entity.default_value)
        for entity in localization_launch.generate_launch_description().entities
        if entity.__class__.__name__ == "DeclareLaunchArgument"
    }
    assert declared_defaults["local_params_file"] == "/config/robot.local.yaml"
