"""docker/config/localization_indoor.yaml keeps GNSS off (Issue #43 section 12).

The gtest of the node passes the same values through parameter_overrides, so it cannot notice a misspelled key or a
gps_topic that was changed to a topic somebody publishes (a usable fix would then silently become the GNSS origin).
"""

from pathlib import Path

import yaml

# <repository>/src/lightnav_localization/test/<this file>
INDOOR_PARAMS_PATH = Path(__file__).resolve().parents[3] / "docker" / "config" / "localization_indoor.yaml"
GNSS_TOPICS_IN_USE = ("/gps/fix", "/fix", "/fix_all", "/rtk/fix", "/rtk/fix_all", "/gnss/merged")


def read_indoor_parameters():
    with INDOOR_PARAMS_PATH.open() as params_file:
        return yaml.safe_load(params_file)["localization_node"]["ros__parameters"]


def test_gps_topic_is_a_topic_nobody_publishes():
    gps_topic = read_indoor_parameters()["gps_topic"]
    assert gps_topic == "/lightnav/gnss_disabled"
    assert gps_topic not in GNSS_TOPICS_IN_USE


def test_mapping_may_start_without_gps_in_the_shared_map_directory():
    parameters = read_indoor_parameters()
    assert parameters["allow_mapping_without_gps"] is True
    assert parameters["map_output_dir"] == "/data/map"
    assert parameters["base_frame"] == "base_footprint"


ROBOT_PARAMS_PATH = INDOOR_PARAMS_PATH.with_name("robot.yaml")


def test_both_robot_parameter_files_use_the_external_gyro():
    """Issue #92: the indoor file replaces robot.yaml (not layered), so each must name the IMU topic itself."""
    for path in (ROBOT_PARAMS_PATH, INDOOR_PARAMS_PATH):
        with path.open() as params_file:
            parameters = yaml.safe_load(params_file)["localization_node"]["ros__parameters"]
        assert parameters["imu_topic"] == "/imu/data_raw", path.name


def test_loop_closure_is_on_indoors_as_in_robot_yaml():
    """User decision 2026-12-02: the indoor file replaces robot.yaml (not layered), so it must switch loop closure on itself."""
    with ROBOT_PARAMS_PATH.open() as params_file:
        robot_parameters = yaml.safe_load(params_file)["localization_node"]["ros__parameters"]
    assert robot_parameters["loop_closure_enabled"] is True
    assert read_indoor_parameters()["loop_closure_enabled"] is True


def test_loop_closure_gap_is_short_enough_for_one_lap_of_a_room():
    """User decision 2026-12-02: a room lap is about 25-30 m, the code default of 50 m would never be reached indoors."""
    assert read_indoor_parameters()["loop_closure_min_path_gap_m"] == 10.0


def test_wheel_slip_detection_is_on_indoors_as_in_robot_yaml():
    """User decision 2026-12-02: wheel slip is a property of the wheels, with or without GNSS (the indoor file is not layered)."""
    with ROBOT_PARAMS_PATH.open() as params_file:
        robot_parameters = yaml.safe_load(params_file)["localization_node"]["ros__parameters"]
    assert robot_parameters["wheel_yaw_slip_threshold_rad"] == 0.05
    assert read_indoor_parameters()["wheel_yaw_slip_threshold_rad"] == 0.05
