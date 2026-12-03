"""docker/config/robot.yaml holds the values that ran on the X13 robot on 2026-11-30 .. 2026-12-03 (user decision 2026-12-03).

The node tests pass values through parameter_overrides, so they cannot notice a misspelled key, a key whose
parameter does not exist in the code yet, or a speed that went above the ceiling of safety_gate_node.
"""

from pathlib import Path

import pytest
import yaml

# <repository>/src/lightnav_bringup/test/<this file>
REPOSITORY_PATH = Path(__file__).resolve().parents[3]
ROBOT_CONFIG_PATH = REPOSITORY_PATH / "docker" / "config" / "robot.yaml"
SOURCE_DIRECTORY_BY_NODE_NAME = {
    "obstacle_monitor": "lightnav_obstacle_monitor",
    "controller_node": "lightnav_controller",
    "pose_adapter_node": "lightnav_pose_adapter",
    "safety_gate_node": "lightnav_safety_gate",
}
SOURCE_SUFFIXES = (".cpp", ".hpp", ".py")


def read_node_parameters(node_name):
    with ROBOT_CONFIG_PATH.open() as config_file:
        return yaml.safe_load(config_file)[node_name]["ros__parameters"]


def source_text_of_package(package_name):
    package_path = REPOSITORY_PATH / "src" / package_name
    source_paths = [
        path
        for path in package_path.rglob("*")
        if path.suffix in SOURCE_SUFFIXES and "test" not in path.relative_to(package_path).parts
    ]
    return "\n".join(path.read_text() for path in source_paths)


def test_commanded_speeds_stay_within_the_ceilings_of_the_safety_gate():
    """The gate clamps to the ceilings; a value above them would never be reached (and hides what the robot really does)."""
    gate_parameters = read_node_parameters("safety_gate_node")
    controller_parameters = read_node_parameters("controller_node")
    assert gate_parameters["v_max_ceiling"] == 0.8
    assert gate_parameters["w_max_ceiling"] == 0.6
    assert controller_parameters["v_max"] <= gate_parameters["v_max_ceiling"]
    assert controller_parameters["w_max"] <= gate_parameters["w_max_ceiling"]


def test_controller_speeds_are_the_x13_values_of_2026_12_02():
    controller_parameters = read_node_parameters("controller_node")
    assert controller_parameters["v_max"] == 0.6
    assert controller_parameters["w_max"] == 0.6
    assert controller_parameters["arc_length_m"] == 0.8


def test_obstacle_monitor_zones_are_the_x13_values_of_2026_12_02():
    obstacle_parameters = read_node_parameters("obstacle_monitor")
    assert obstacle_parameters["stop_zone_x_m"] == 0.5
    assert obstacle_parameters["stop_zone_y_half_m"] == 0.25
    assert obstacle_parameters["inflation_radius_m"] == 0.2


def test_obstacle_memory_is_the_x13_setting_of_2026_12_02():
    obstacle_parameters = read_node_parameters("obstacle_monitor")
    assert obstacle_parameters["memory_frame"] == "map"
    assert obstacle_parameters["memory_max_age_s"] == 5.0
    assert obstacle_parameters["blind_radius_m"] == 0.0
    assert obstacle_parameters["memory_max_range_m"] == 3.0
    assert obstacle_parameters["memory_unobserved_max_age_s"] == 10.0


def test_pose_adapter_keeps_poses_while_the_map_is_still_being_built():
    """Default 4.0 m^2 dropped every pose after about 30 m of GNSS-less mapping, and nav stopped (POSE_STALE)."""
    assert read_node_parameters("pose_adapter_node")["max_position_variance_m2"] == 10000.0


@pytest.mark.parametrize("node_name", sorted(SOURCE_DIRECTORY_BY_NODE_NAME))
def test_every_key_names_a_parameter_that_exists_in_the_code(node_name):
    """A key no node declares is ignored without a message, so the value would silently not apply."""
    source_text = source_text_of_package(SOURCE_DIRECTORY_BY_NODE_NAME[node_name])
    assert source_text, "the scan of the package found no source file"
    unknown_keys = [key for key in read_node_parameters(node_name) if f'"{key}"' not in source_text]
    assert not unknown_keys, f"{node_name}: {unknown_keys}"
