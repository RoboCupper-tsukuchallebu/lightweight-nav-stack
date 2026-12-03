"""localization.launch.py drives the lifecycle through lifecycle_supervisor, not through launch events (Issue #82).

An `OnStateTransition` handler waits for the `transition_event` message, which a late subscription can miss, so the launch
must not register one. These checks call the launch file's launch_setup; no node is started.
"""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch_ros.actions import LifecycleNode, Node

LAUNCH_FILE_PATH = Path(__file__).resolve().parents[1] / "launch" / "localization.launch.py"


@pytest.fixture(scope="module")
def localization_launch():
    spec = importlib.util.spec_from_file_location("localization_launch_under_test", LAUNCH_FILE_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_context(mode, local_params_file=""):
    """An empty local_params_file is "no site overlay": nothing is read from /config/robot.local.yaml of the machine."""
    context = LaunchContext()
    context.launch_configurations["mode"] = mode
    context.launch_configurations["params_file"] = "/unused/params.yaml"
    context.launch_configurations["map_file"] = ""
    context.launch_configurations["map_yaml"] = ""
    context.launch_configurations["local_params_file"] = str(local_params_file)
    return context


@pytest.mark.parametrize("mode", ["localization", "mapping"])
def test_entities_are_the_node_and_one_supervisor_and_no_event_handler(localization_launch, mode):
    entities = localization_launch.launch_setup(make_context(mode))

    assert len(entities) == 2
    node, supervisor = entities
    assert isinstance(node, LifecycleNode)
    assert isinstance(supervisor, Node) and not isinstance(supervisor, LifecycleNode)
    assert supervisor.node_package == "lightnav_bringup"
    assert supervisor.node_executable == "lifecycle_supervisor"


def test_site_overlay_is_read_and_the_supervisor_is_still_started(localization_launch, tmp_path, monkeypatch):
    parameters_of_node = []

    class RecordingLifecycleNode(LifecycleNode):
        def __init__(self, *, parameters, **keyword_arguments):
            parameters_of_node.append(parameters)
            super().__init__(parameters=parameters, **keyword_arguments)

    monkeypatch.setattr(localization_launch, "LifecycleNode", RecordingLifecycleNode)
    overlay_path = tmp_path / "robot.local.yaml"
    overlay_path.write_text("localization_node:\n  ros__parameters:\n    gps_min_interval_s: 2.0\n", encoding="utf-8")

    entities = localization_launch.launch_setup(make_context("localization", overlay_path))

    assert len(entities) == 2
    assert entities[1].node_executable == "lifecycle_supervisor"
    # params_file, the checked copy of the overlay, then the launch arguments (the later one wins).
    assert len(parameters_of_node[0]) == 3
    assert parameters_of_node[0][2] == {"mode": "localization"}


def test_unknown_mode_is_refused(localization_launch):
    with pytest.raises(RuntimeError, match="mode must be one of"):
        localization_launch.launch_setup(make_context("tracking"))
