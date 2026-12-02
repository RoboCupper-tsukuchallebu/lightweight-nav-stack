"""What robot.launch.py passes to every node: robot.yaml first, then a checked copy of robot.local.yaml when it exists.

No node is started here (test_robot_launch_local_overlay.py checks that an overlaid value reaches a running node).
Later parameter files win in ROS 2, so the order of the list is the first part of the contract; the second part is
that the overlay can only hold the nodes the viewer tunes (never safety_gate_node's ceilings) in a shape rcl accepts,
and that every node reads the bytes that were checked.
"""

import hashlib
import importlib.util
import os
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
VALID_OVERLAY = (
    "controller_node:\n  ros__parameters:\n    v_max: 0.25\n    arc_candidate_count: 7\n"
    "obstacle_monitor:\n  ros__parameters:\n    stop_zone_x_m: 0.40\n"
    "lightnav_mission:\n  ros__parameters:\n    default_arrival_radius_m: 1.50\n"
)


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


def launch_configurations_for(robot_config_path, overlay_path, safety_gate="true"):
    return {
        "robot_config": str(robot_config_path),
        "robot_local_config": str(overlay_path),
        "safety_gate": safety_gate,
    }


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


def test_overlay_copy_is_passed_after_robot_config_to_every_node(
    robot_launch, robot_config_path, tmp_path, monkeypatch
):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(VALID_OVERLAY, encoding="utf-8")

    node_parameters = collect_node_parameters(
        robot_launch, monkeypatch, launch_configurations_for(robot_config_path, overlay_path)
    )

    assert set(node_parameters) == set(EXPECTED_NODE_NAMES)
    applied_paths = set()
    for name, parameter_files in node_parameters.items():
        assert len(parameter_files) == 2, name
        assert parameter_files[0] == robot_config_path, name
        applied_paths.add(parameter_files[1])
    # Every node gets the same copy, with the bytes that were checked.
    assert len(applied_paths) == 1
    (applied_path,) = applied_paths
    assert applied_path != overlay_path
    assert applied_path.read_text(encoding="utf-8") == VALID_OVERLAY


def test_nodes_read_the_checked_bytes_even_when_the_file_changes_afterwards(
    robot_launch, robot_config_path, tmp_path, monkeypatch
):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(VALID_OVERLAY, encoding="utf-8")
    node_parameters = collect_node_parameters(
        robot_launch, monkeypatch, launch_configurations_for(robot_config_path, overlay_path)
    )

    # What a viewer writing in place (or a rename) could do before the node processes start.
    overlay_path.write_text("safety_gate_node:\n  ros__parameters:\n    v_max_ceiling: .nan\n", encoding="utf-8")

    for parameter_files in node_parameters.values():
        assert parameter_files[1].read_text(encoding="utf-8") == VALID_OVERLAY


def test_applied_overlay_sha256_and_parameter_names_are_logged_at_info(robot_launch, tmp_path, monkeypatch):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(VALID_OVERLAY, encoding="utf-8")
    messages = []

    class RecordingLogger:
        def info(self, message):
            messages.append(message)

    monkeypatch.setattr(robot_launch.launch.logging, "get_logger", lambda name: RecordingLogger())

    overlay = robot_launch.read_local_overlay(str(overlay_path))

    expected_hash = hashlib.sha256(VALID_OVERLAY.encode("utf-8")).hexdigest()
    assert overlay.sha256 == expected_hash
    assert len(messages) == 1
    assert expected_hash in messages[0]
    assert str(overlay_path) in messages[0]
    for parameter_name in (
        "controller_node.v_max",
        "controller_node.arc_candidate_count",
        "obstacle_monitor.stop_zone_x_m",
        "lightnav_mission.default_arrival_radius_m",
    ):
        assert parameter_name in messages[0]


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
        robot_launch, monkeypatch, launch_configurations_for(robot_config_path, overlay_path)
    )

    assert set(node_parameters) == set(EXPECTED_NODE_NAMES)
    for name, parameter_files in node_parameters.items():
        assert parameter_files == [robot_config_path], name


def test_empty_overlay_argument_leaves_only_robot_config(robot_launch, robot_config_path, monkeypatch):
    node_parameters = collect_node_parameters(
        robot_launch, monkeypatch, launch_configurations_for(robot_config_path, "")
    )

    assert all(parameter_files == [robot_config_path] for parameter_files in node_parameters.values())


def test_overlay_that_is_a_directory_is_ignored(robot_launch, robot_config_path, tmp_path, monkeypatch):
    # What Docker creates in place of a missing bind-mount source.
    overlay_directory = tmp_path / "robot.local.yaml"
    overlay_directory.mkdir()

    node_parameters = collect_node_parameters(
        robot_launch, monkeypatch, launch_configurations_for(robot_config_path, overlay_directory, safety_gate="false")
    )

    assert "safety_gate_node" not in node_parameters
    assert all(parameter_files == [robot_config_path] for parameter_files in node_parameters.values())


def assert_launch_stops(robot_launch, robot_config_path, overlay_path, monkeypatch, message_pattern):
    with pytest.raises(RuntimeError, match=message_pattern) as raised:
        collect_node_parameters(robot_launch, monkeypatch, launch_configurations_for(robot_config_path, overlay_path))
    assert str(overlay_path) in str(raised.value)


@pytest.mark.parametrize(
    ("overlay_content", "rejected_node_name"),
    [
        pytest.param(
            "safety_gate_node:\n  ros__parameters:\n    v_max_ceiling: 3.0\n", "safety_gate_node", id="safety-gate-ceiling"
        ),
        pytest.param(
            "safety_gate_node:\n  ros__parameters:\n    v_max_ceiling: .nan\n", "safety_gate_node", id="safety-gate-nan"
        ),
        pytest.param("/**:\n  ros__parameters:\n    v_max_ceiling: 2.5\n", "/**", id="wildcard"),
        pytest.param("/controller_node:\n  ros__parameters:\n    v_max: 0.2\n", "/controller_node", id="slash-name"),
        pytest.param("pose_adapter_node:\n  ros__parameters:\n    x: 1.0\n", "pose_adapter_node", id="pose-adapter"),
        pytest.param("planner_node:\n  ros__parameters:\n    x: 1.0\n", "planner_node", id="planner"),
        pytest.param("/ns/controller_node:\n  ros__parameters:\n    v_max: 0.2\n", "/ns/controller_node", id="namespaced"),
        pytest.param("some_other_node:\n  ros__parameters:\n    x: 1.0\n", "some_other_node", id="unknown-node"),
        pytest.param(
            VALID_OVERLAY + "safety_gate_node:\n  ros__parameters:\n    w_max_ceiling: 9.0\n",
            "safety_gate_node",
            id="allowed-nodes-do-not-excuse-a-forbidden-one",
        ),
    ],
)
def test_node_outside_the_allowlist_stops_the_launch_naming_file_and_node(
    robot_launch, robot_config_path, tmp_path, monkeypatch, overlay_content, rejected_node_name
):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(overlay_content, encoding="utf-8")

    with pytest.raises(RuntimeError) as raised:
        collect_node_parameters(robot_launch, monkeypatch, launch_configurations_for(robot_config_path, overlay_path))

    assert str(overlay_path) in str(raised.value)
    assert f"'{rejected_node_name}'" in str(raised.value)
    assert "not allowed" in str(raised.value)


@pytest.mark.parametrize(
    "overlay_content",
    [
        pytest.param("controller_node: [unclosed\n", id="broken-syntax"),
        pytest.param("- controller_node\n- obstacle_monitor\n", id="top-level-list"),
        pytest.param("just a string\n", id="top-level-scalar"),
        pytest.param("controller_node:\n  ros__parameters:\n", id="empty-ros-parameters"),
        pytest.param("controller_node:\n", id="node-without-content"),
        pytest.param("controller_node:\n  v_max: 0.25\n", id="no-ros-parameters-key"),
        pytest.param("controller_node:\n  ros__parameters: 0.25\n", id="ros-parameters-not-a-mapping"),
        pytest.param("controller_node:\n  ros__parameters:\n    v_max: .nan\n", id="nan-value"),
        pytest.param("controller_node:\n  ros__parameters:\n    v_max: .inf\n", id="inf-value"),
        pytest.param("controller_node:\n  ros__parameters:\n    v_max: {a: 1.0}\n", id="mapping-value"),
        pytest.param("controller_node:\n  ros__parameters:\n    v_max: null\n", id="null-value"),
        pytest.param("controller_node:\n  ros__parameters:\n    values: [1, 2.5]\n", id="mixed-array"),
        pytest.param("controller_node:\n  ros__parameters:\n    values: []\n", id="empty-array"),
        pytest.param("controller_node:\n  ros__parameters:\n    values: [[1.0], [2.0]]\n", id="nested-array"),
    ],
)
def test_malformed_overlay_stops_the_launch_naming_the_file(
    robot_launch, robot_config_path, tmp_path, monkeypatch, overlay_content
):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(overlay_content, encoding="utf-8")

    assert_launch_stops(robot_launch, robot_config_path, overlay_path, monkeypatch, "valid YAML|must be|needs a non-empty")


def test_overlay_that_is_not_utf8_stops_the_launch(robot_launch, robot_config_path, tmp_path, monkeypatch):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_bytes(b"controller_node:\n  ros__parameters:\n    v_max: \xff\xfe\n")

    assert_launch_stops(robot_launch, robot_config_path, overlay_path, monkeypatch, "not valid YAML")


@pytest.mark.skipif(os.geteuid() == 0, reason="root can read a file with mode 000")
def test_overlay_that_cannot_be_read_stops_the_launch(robot_launch, robot_config_path, tmp_path, monkeypatch):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(VALID_OVERLAY, encoding="utf-8")
    overlay_path.chmod(0o000)
    try:
        assert_launch_stops(robot_launch, robot_config_path, overlay_path, monkeypatch, "cannot be read")
    finally:
        overlay_path.chmod(0o600)


def test_overlay_values_of_the_viewer_form_are_accepted(robot_launch, tmp_path):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(
        "# written by the viewer\ncontroller_node:\n  ros__parameters:\n    v_max: 0.30\n    waypoints: [1.0, 2.0]\n",
        encoding="utf-8",
    )

    overlay = robot_launch.read_local_overlay(str(overlay_path))

    assert overlay.parameter_names == ("controller_node.v_max", "controller_node.waypoints")


def test_allowlist_is_the_viewer_nodes_and_localization_node(robot_launch):
    assert robot_launch.ALLOWED_OVERLAY_NODE_NAMES == (
        "obstacle_monitor",
        "controller_node",
        "lightnav_mission",
        "localization_node",
    )


def test_file_with_the_nodes_of_both_launches_is_accepted_and_passed_whole(
    robot_launch, robot_config_path, tmp_path, monkeypatch
):
    # One robot.local.yaml serves nav and localization; rcl ignores the sections of the nodes that are not in a process.
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_content = VALID_OVERLAY + "localization_node:\n  ros__parameters:\n    gps_min_interval_s: 2.0\n"
    overlay_path.write_text(overlay_content, encoding="utf-8")

    node_parameters = collect_node_parameters(
        robot_launch, monkeypatch, launch_configurations_for(robot_config_path, overlay_path)
    )

    for parameter_files in node_parameters.values():
        assert parameter_files[1].read_text(encoding="utf-8") == overlay_content


@pytest.mark.parametrize(
    "value",
    ["inf", "-inf", "nan", "Infinity", "-Infinity", "1e3", "1E-2", "y", "n", "Y", "'yes'", '"no"', "'on'", "'false'", "'1.5'", "'0x10'", "'12'"],
)
def test_string_that_rcl_could_read_as_a_bool_or_a_number_stops_the_launch(
    robot_launch, robot_config_path, tmp_path, monkeypatch, value
):
    # PyYAML keeps these as strings, rcl turns plain y/n/yes/no/on/off into bools and inf/nan/1e3 into doubles.
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(f"controller_node:\n  ros__parameters:\n    v_max: {value}\n", encoding="utf-8")

    assert_launch_stops(robot_launch, robot_config_path, overlay_path, monkeypatch, "must be a finite scalar")


def test_string_in_an_array_that_rcl_could_read_differently_stops_the_launch(
    robot_launch, robot_config_path, tmp_path, monkeypatch
):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text("controller_node:\n  ros__parameters:\n    names: [a, inf]\n", encoding="utf-8")

    assert_launch_stops(robot_launch, robot_config_path, overlay_path, monkeypatch, "must be a finite scalar")


@pytest.mark.parametrize("value", ["base_footprint", "/fix", "robot_1", "0.30", "7", "true", "-0.5", "[0.1, 0.2]"])
def test_ordinary_values_are_accepted(robot_launch, tmp_path, value):
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text(f"controller_node:\n  ros__parameters:\n    some_parameter: {value}\n", encoding="utf-8")

    overlay = robot_launch.read_local_overlay(str(overlay_path))

    assert overlay.parameter_names == ("controller_node.some_parameter",)


def test_overlay_argument_defaults_to_the_container_path(robot_launch):
    assert robot_launch.DEFAULT_ROBOT_LOCAL_CONFIG == "/config/robot.local.yaml"
    declared_defaults = {
        entity.name: [str(part.text) for part in entity.default_value]
        for entity in robot_launch.generate_launch_description().entities
        if entity.__class__.__name__ == "DeclareLaunchArgument"
    }
    assert declared_defaults["robot_local_config"] == ["/config/robot.local.yaml"]
    assert declared_defaults["robot_config"] == ["/config/robot.yaml"]
