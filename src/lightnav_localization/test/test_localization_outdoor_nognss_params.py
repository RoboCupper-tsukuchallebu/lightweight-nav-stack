"""docker/config/localization_outdoor_nognss.yaml is robot.yaml without GNSS (user decision 2026-11-30).

The node tests pass values through parameter_overrides, so they cannot notice a misspelled key, a gps_topic that somebody
publishes (a usable fix would then become the GNSS origin), or a value of robot.yaml that was changed in only one of the
two files. The files replace each other as params_file (they are not layered), so each must be complete.
"""

import re
from pathlib import Path

import yaml

# <repository>/src/lightnav_localization/test/<this file>
REPOSITORY_PATH = Path(__file__).resolve().parents[3]
DOCKER_CONFIG_PATH = REPOSITORY_PATH / "docker" / "config"
ROBOT_PARAMS_PATH = DOCKER_CONFIG_PATH / "robot.yaml"
NOGNSS_PARAMS_PATH = DOCKER_CONFIG_PATH / "localization_outdoor_nognss.yaml"
NODE_SOURCE_PATH = Path(__file__).resolve().parents[1] / "src" / "localization_node.cpp"

GNSS_TOPICS_IN_USE = ("/gps/fix", "/fix", "/fix_all", "/rtk/fix", "/rtk/fix_all", "/gnss/merged")
DISABLED_GNSS_TOPIC = "/lightnav/gnss_disabled"

# The keys of localization_node whose value or presence differs between the two files.
# (wheel_yaw_slip_threshold_rad is in both since the user decision of 2026-12-02.)
EXPECTED_DIFFERENT_KEYS = {
    "gps_topic",
    "allow_mapping_without_gps",
    "gps_gate_mahalanobis",
}


def read_localization_parameters(path):
    with path.open() as params_file:
        return yaml.safe_load(params_file)["localization_node"]["ros__parameters"]


def declared_parameter_names():
    source = NODE_SOURCE_PATH.read_text()
    return set(re.findall(r'declare_parameter<.+?>\(\s*"([^"]+)"', source))


def test_gps_topic_is_a_topic_nobody_publishes():
    gps_topic = read_localization_parameters(NOGNSS_PARAMS_PATH)["gps_topic"]
    assert gps_topic == DISABLED_GNSS_TOPIC
    assert gps_topic not in GNSS_TOPICS_IN_USE


def test_mapping_may_start_without_gps_in_the_shared_map_directory():
    parameters = read_localization_parameters(NOGNSS_PARAMS_PATH)
    assert parameters["allow_mapping_without_gps"] is True
    assert parameters["map_output_dir"] == "/data/map"
    assert parameters["base_frame"] == "base_footprint"


def test_every_key_is_a_parameter_the_node_declares():
    declared = declared_parameter_names()
    assert "gps_topic" in declared, "the declare_parameter pattern no longer matches localization_node.cpp"
    for path in (ROBOT_PARAMS_PATH, NOGNSS_PARAMS_PATH):
        unknown_keys = set(read_localization_parameters(path)) - declared
        assert not unknown_keys, f"{path.name}: {sorted(unknown_keys)}"


def test_only_the_known_keys_differ_from_robot_yaml():
    robot_parameters = read_localization_parameters(ROBOT_PARAMS_PATH)
    nognss_parameters = read_localization_parameters(NOGNSS_PARAMS_PATH)
    different_keys = {
        key
        for key in set(robot_parameters) | set(nognss_parameters)
        if robot_parameters.get(key, object()) != nognss_parameters.get(key, object())
    }
    assert different_keys == EXPECTED_DIFFERENT_KEYS


def test_robot_yaml_listens_to_the_merged_gnss_topic():
    assert read_localization_parameters(ROBOT_PARAMS_PATH)["gps_topic"] == "/gnss/merged"


def test_wheel_slip_detection_and_loop_closure_are_on_without_gnss_too():
    """User decision 2026-12-02: neither depends on GNSS."""
    robot_parameters = read_localization_parameters(ROBOT_PARAMS_PATH)
    nognss_parameters = read_localization_parameters(NOGNSS_PARAMS_PATH)
    assert nognss_parameters["wheel_yaw_slip_threshold_rad"] == robot_parameters["wheel_yaw_slip_threshold_rad"] == 0.05
    assert nognss_parameters["loop_closure_enabled"] is True
