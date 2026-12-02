"""The parameters localization.launch.py passes to localization_node.

Order (the later one wins in ROS 2): params_file, then a checked copy of robot.local.yaml (site tuning written by
tsukuchalle_viewer) when it holds parameters, then the launch arguments mode / map_file / map_yaml. Only
localization_node may appear in the overlay, in a shape rcl accepts. No node is started here.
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

    assert len(parameters) == 3
    assert parameters[0] == str(params_file_path)
    assert parameters[1] != str(overlay_path)
    assert Path(parameters[1]).read_text(encoding="utf-8") == VALID_OVERLAY
    assert parameters[2] == {"mode": "mapping", "map_file": "/data/map/map.pcd", "map_yaml": "/data/map/map.yaml"}


def test_node_reads_the_checked_bytes_even_when_the_file_changes_afterwards(
    localization_launch, params_file_path, tmp_path, monkeypatch
):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(VALID_OVERLAY, encoding="utf-8")
    parameters = collect_node_parameters(
        localization_launch, monkeypatch, build_launch_configurations(params_file_path, overlay_path)
    )

    overlay_path.write_text("localization_node:\n  ros__parameters:\n    gps_min_interval_s: .nan\n", encoding="utf-8")

    assert Path(parameters[1]).read_text(encoding="utf-8") == VALID_OVERLAY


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


@pytest.mark.parametrize(
    "overlay_content",
    [
        pytest.param("localization_node: [unclosed\n", id="broken-syntax"),
        pytest.param("- localization_node\n", id="top-level-list"),
        pytest.param("localization_node:\n  ros__parameters:\n", id="empty-ros-parameters"),
        pytest.param("localization_node:\n  gps_min_interval_s: 2.0\n", id="no-ros-parameters-key"),
        pytest.param("localization_node:\n  ros__parameters:\n    gps_min_interval_s: .nan\n", id="nan-value"),
        pytest.param("localization_node:\n  ros__parameters:\n    gps_min_interval_s: {a: 1.0}\n", id="mapping-value"),
        pytest.param("localization_node:\n  ros__parameters:\n    values: [1, 2.5]\n", id="mixed-array"),
    ],
)
def test_malformed_overlay_stops_the_launch_naming_the_file(
    localization_launch, params_file_path, tmp_path, monkeypatch, overlay_content
):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(overlay_content, encoding="utf-8")

    with pytest.raises(RuntimeError) as raised:
        collect_node_parameters(
            localization_launch, monkeypatch, build_launch_configurations(params_file_path, overlay_path)
        )

    assert str(overlay_path) in str(raised.value)


@pytest.mark.parametrize(
    ("overlay_content", "rejected_node_name"),
    [
        pytest.param("safety_gate_node:\n  ros__parameters:\n    v_max_ceiling: 3.0\n", "safety_gate_node", id="safety-gate"),
        pytest.param("/**:\n  ros__parameters:\n    gps_min_interval_s: 2.0\n", "/**", id="wildcard"),
        pytest.param("/ns/localization_node:\n  ros__parameters:\n    x: 1.0\n", "/ns/localization_node", id="namespaced"),
        pytest.param("planner_node:\n  ros__parameters:\n    x: 1.0\n", "planner_node", id="planner"),
        pytest.param(
            VALID_OVERLAY + "pose_adapter_node:\n  ros__parameters:\n    x: 1.0\n",
            "pose_adapter_node",
            id="allowed-node-does-not-excuse-another",
        ),
    ],
)
def test_node_outside_the_allowlist_stops_the_launch_naming_file_and_node(
    localization_launch, params_file_path, tmp_path, monkeypatch, overlay_content, rejected_node_name
):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(overlay_content, encoding="utf-8")

    with pytest.raises(RuntimeError) as raised:
        collect_node_parameters(
            localization_launch, monkeypatch, build_launch_configurations(params_file_path, overlay_path)
        )

    assert str(overlay_path) in str(raised.value)
    assert f"'{rejected_node_name}'" in str(raised.value)
    assert "not allowed" in str(raised.value)


def test_allowlist_is_the_viewer_nodes_and_localization_node(localization_launch):
    assert localization_launch.ALLOWED_OVERLAY_NODE_NAMES == (
        "obstacle_monitor",
        "controller_node",
        "lightnav_mission",
        "localization_node",
    )


def test_file_with_the_nodes_of_both_launches_is_accepted_and_passed_whole(
    localization_launch, params_file_path, tmp_path, monkeypatch
):
    # One robot.local.yaml serves nav and localization; rcl ignores the sections of the nodes that are not in a process.
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_content = (
        "controller_node:\n  ros__parameters:\n    v_max: 0.25\n"
        "obstacle_monitor:\n  ros__parameters:\n    stop_zone_x_m: 0.40\n"
        "lightnav_mission:\n  ros__parameters:\n    default_arrival_radius_m: 1.50\n" + VALID_OVERLAY
    )
    overlay_path.write_text(overlay_content, encoding="utf-8")

    parameters = collect_node_parameters(
        localization_launch, monkeypatch, build_launch_configurations(params_file_path, overlay_path)
    )

    assert Path(parameters[1]).read_text(encoding="utf-8") == overlay_content


@pytest.mark.parametrize(
    "value",
    ["inf", "-inf", "nan", "Infinity", "1e3", "y", "n", "'yes'", '"no"', "'on'", "'1.5'", "'0x10'"],
)
def test_string_that_rcl_could_read_as_a_bool_or_a_number_stops_the_launch(
    localization_launch, params_file_path, tmp_path, monkeypatch, value
):
    # PyYAML keeps these as strings, rcl turns plain y/n/yes/no/on/off into bools and inf/nan/1e3 into doubles.
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(f"localization_node:\n  ros__parameters:\n    gps_topic: {value}\n", encoding="utf-8")

    with pytest.raises(RuntimeError, match="must be a finite scalar") as raised:
        collect_node_parameters(
            localization_launch, monkeypatch, build_launch_configurations(params_file_path, overlay_path)
        )

    assert str(overlay_path) in str(raised.value)


@pytest.mark.parametrize("value", ["/fix", "/gnss/merged", "base_footprint", "1.0", "true"])
def test_ordinary_values_are_accepted(localization_launch, tmp_path, value):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(f"localization_node:\n  ros__parameters:\n    gps_topic: {value}\n", encoding="utf-8")

    overlay = localization_launch.read_local_overlay(str(overlay_path))

    assert overlay.parameter_names == ("localization_node.gps_topic",)


def test_overlay_argument_defaults_to_the_container_path(localization_launch):
    assert localization_launch.DEFAULT_LOCAL_PARAMS_FILE == "/config/robot.local.yaml"
    declared_defaults = {
        entity.name: "".join(str(part.text) for part in entity.default_value)
        for entity in localization_launch.generate_launch_description().entities
        if entity.__class__.__name__ == "DeclareLaunchArgument"
    }
    assert declared_defaults["local_params_file"] == "/config/robot.local.yaml"
