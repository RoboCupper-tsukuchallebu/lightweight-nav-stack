"""gamepad_waypoints の判定とファイル操作（ROS 非依存）の試験。"""

import errno
import os
from datetime import UTC, datetime

import pytest
import yaml
from lightnav_mission.gamepad_waypoint_store import (
    claim_new_waypoint_file,
    load_existing_records,
    save_records,
)
from lightnav_mission.gamepad_waypoints_logic import (
    DEFAULT_ALLOWED_STATES,
    LOCALIZATION_STATE_NAMES,
    GamepadConfigurationError,
    RegistrationContext,
    detect_press,
    find_registration_rejection,
    is_button_pressed,
    parse_allowed_states,
    position_std_from_covariance,
    validate_buttons,
    validate_timeouts,
)
from lightnav_mission.waypoint_files import (
    WaypointFileError,
    WaypointRecord,
    write_yaml_atomically,
)

from lightnav_msgs.msg import LocalizationStatus

ALLOWED = parse_allowed_states(DEFAULT_ALLOWED_STATES)


def make_context(**changes) -> RegistrationContext:
    values = {
        "pose_frame_id": "map", "pose_values": (1.0, 2.0, 0.5), "seconds_since_pose": 0.1,
        "localization_state": LocalizationStatus.TRACKING,
        "localization_mode": LocalizationStatus.MODE_LOCALIZATION, "seconds_since_status": 0.2,
    }
    return RegistrationContext(**{**values, **changes})


def test_state_names_match_localization_status_constants():
    for number, name in LOCALIZATION_STATE_NAMES.items():
        assert getattr(LocalizationStatus, name) == number
    assert len(LOCALIZATION_STATE_NAMES) == 6


def test_detect_press_fires_only_on_the_change_to_pressed():
    released, pressed = [0] * 8, [0, 0, 0, 0, 0, 1, 0, 0]
    assert detect_press(released, pressed, 5)
    assert not detect_press(pressed, pressed, 5)
    assert not detect_press(pressed, released, 5)
    assert not detect_press(released, pressed, 4)


def test_button_index_beyond_the_array_counts_as_not_pressed():
    assert not is_button_pressed([1, 1], 5)
    assert not detect_press([], [1, 1], 5)
    assert not is_button_pressed([1], -1)


@pytest.mark.parametrize("state_name", ["TRACKING", "ODOM_ONLY", "GPS_ONLY"])
def test_default_allowed_states_accept_registration(state_name):
    state = getattr(LocalizationStatus, state_name)
    assert find_registration_rejection(make_context(localization_state=state), ALLOWED, 0.5, 2.0) == ""


@pytest.mark.parametrize("state_name", ["LOST", "INPUT_STALE", "INITIALIZING"])
def test_default_allowed_states_reject_the_others_and_name_state_and_mode(state_name):
    context = make_context(
        localization_state=getattr(LocalizationStatus, state_name),
        localization_mode=LocalizationStatus.MODE_MAPPING)
    reason = find_registration_rejection(context, ALLOWED, 0.5, 2.0)
    assert state_name in reason and "MAPPING" in reason


@pytest.mark.parametrize("changes,expected", [
    ({"pose_values": None, "seconds_since_pose": None}, "位置"),
    ({"seconds_since_pose": 0.6}, "位置が古い"),
    ({"pose_frame_id": "odom"}, "frame_id"),
    ({"pose_values": (float("nan"), 0.0, 0.0)}, "非有限"),
    ({"localization_state": None, "seconds_since_status": None}, "まだ受信していない"),
    ({"seconds_since_status": 2.5}, "状態が古い"),
])
def test_stale_or_invalid_input_is_rejected_with_a_reason(changes, expected):
    assert expected in find_registration_rejection(make_context(**changes), ALLOWED, 0.5, 2.0)


def test_position_std_is_the_larger_of_x_and_y_and_never_blocks(tmp_path):
    covariance = [0.0] * 36
    covariance[0], covariance[7] = 4.0, 9.0
    assert position_std_from_covariance(covariance) == pytest.approx(3.0)
    covariance[0] = covariance[7] = 1.0e6  # 大きくても値は返す（登録は拒まない）
    assert position_std_from_covariance(covariance) == pytest.approx(1000.0)
    covariance[0] = float("nan")
    assert position_std_from_covariance(covariance) is None
    assert position_std_from_covariance([]) is None


def test_allowed_states_rejects_unknown_or_empty():
    with pytest.raises(GamepadConfigurationError):
        parse_allowed_states(["TRACKING", "FLYING"])
    with pytest.raises(GamepadConfigurationError):
        parse_allowed_states([])


def test_buttons_must_differ_and_avoid_reserved_buttons():
    validate_buttons(5, 4, [0, 6, 7])
    for register, undo in ((5, 5), (0, 4), (5, 7), (-1, 4)):
        with pytest.raises(GamepadConfigurationError):
            validate_buttons(register, undo, [0, 6, 7])


def test_timeouts_must_be_positive_and_finite():
    validate_timeouts(0.5, 2.0)
    for pose_timeout, status_timeout in ((0.0, 2.0), (0.5, float("inf")), (-1.0, 2.0)):
        with pytest.raises(GamepadConfigurationError):
            validate_timeouts(pose_timeout, status_timeout)


def test_claim_reserves_the_name_even_when_started_in_the_same_second(tmp_path):
    moment = datetime(2026, 12, 2, 3, 4, 5, tzinfo=UTC)
    first = claim_new_waypoint_file(str(tmp_path), moment)
    second = claim_new_waypoint_file(str(tmp_path), moment)
    assert os.path.basename(first) == "gamepad_20261202_030405.yaml"
    assert os.path.basename(second) == "gamepad_20261202_030405_2.yaml"
    assert load_existing_records(first) == ()  # 名前だけ押さえた 0 点のファイル


def test_claim_creates_the_missing_directory(tmp_path):
    path = claim_new_waypoint_file(str(tmp_path / "waypoints"))
    assert os.path.isfile(path)


def test_claim_does_not_overwrite_an_existing_file(tmp_path):
    moment = datetime(2026, 12, 2, 3, 4, 5, tzinfo=UTC)
    existing = tmp_path / "gamepad_20261202_030405.yaml"
    existing.write_text("keep: me\n", encoding="utf-8")
    claimed = claim_new_waypoint_file(str(tmp_path), moment)
    assert claimed != str(existing)
    assert existing.read_text(encoding="utf-8") == "keep: me\n"


def test_saved_records_are_readable_by_the_send_waypoints_loader(tmp_path):
    from lightnav_mission.waypoint_files import load_waypoints_file
    path = str(tmp_path / "out.yaml")
    records = (WaypointRecord(x=1.0, y=2.0, yaw=0.5, stamp=3.0),)
    save_records(path, records)
    assert load_waypoints_file(path) == list(records)
    with open(path, encoding="utf-8") as file:
        assert yaml.safe_load(file)["recorded_with"] == "gamepad"
    assert load_existing_records(path) == records


def test_load_existing_rejects_a_broken_file(tmp_path):
    path = tmp_path / "broken.yaml"
    path.write_text("waypoints: [1, 2]\n", encoding="utf-8")
    with pytest.raises(WaypointFileError):
        load_existing_records(str(path))
    with pytest.raises(WaypointFileError):
        load_existing_records(str(tmp_path / "missing.yaml"))


def test_atomic_write_fsyncs_the_file_before_replace_and_the_directory_after(tmp_path, monkeypatch):
    events = []
    real_fsync, real_replace = os.fsync, os.replace
    monkeypatch.setattr(os, "fsync", lambda descriptor: (events.append("fsync"), real_fsync(descriptor)))
    monkeypatch.setattr(
        os, "replace", lambda source, target: (events.append("replace"), real_replace(source, target)))
    write_yaml_atomically(str(tmp_path / "out.yaml"), {"a": 1})
    assert events == ["fsync", "replace", "fsync"]


def test_atomic_write_tolerates_a_filesystem_without_directory_fsync(tmp_path, monkeypatch):
    real_fsync = os.fsync
    open_directory_descriptors = []
    real_open = os.open

    def recording_open(path, flags, *args):
        descriptor = real_open(path, flags, *args)
        if os.path.isdir(path):
            open_directory_descriptors.append(descriptor)
        return descriptor

    def fsync_without_directory_support(descriptor):
        if descriptor in open_directory_descriptors:
            raise OSError(errno.EINVAL, "directory fsync is not supported")
        real_fsync(descriptor)

    monkeypatch.setattr(os, "open", recording_open)
    monkeypatch.setattr(os, "fsync", fsync_without_directory_support)
    write_yaml_atomically(str(tmp_path / "out.yaml"), {"a": 1})
    assert yaml.safe_load((tmp_path / "out.yaml").read_text()) == {"a": 1}


def test_directory_fsync_failure_after_replace_returns_false_and_keeps_the_new_file(
    tmp_path, monkeypatch
):
    real_fsync = os.fsync
    state = {"calls": 0}

    def failing_second_fsync(descriptor):
        state["calls"] += 1
        if state["calls"] == 2:
            raise OSError(errno.EIO, "I/O error")
        real_fsync(descriptor)

    monkeypatch.setattr(os, "fsync", failing_second_fsync)
    target = tmp_path / "out.yaml"
    assert write_yaml_atomically(str(target), {"a": 1}) is False
    assert yaml.safe_load(target.read_text()) == {"a": 1}
    assert os.listdir(tmp_path) == ["out.yaml"]


def test_atomic_write_returns_true_when_everything_is_synced(tmp_path):
    assert write_yaml_atomically(str(tmp_path / "out.yaml"), {"a": 1}) is True


def test_file_fsync_failure_leaves_the_old_file_and_raises(tmp_path, monkeypatch):
    target = tmp_path / "out.yaml"
    write_yaml_atomically(str(target), {"a": 1})

    def failing_fsync(descriptor):
        raise OSError(errno.EIO, "I/O error")

    monkeypatch.setattr(os, "fsync", failing_fsync)
    with pytest.raises(OSError):
        write_yaml_atomically(str(target), {"a": 2})
    assert yaml.safe_load(target.read_text()) == {"a": 1}
    assert os.listdir(tmp_path) == ["out.yaml"]


def test_position_std_survives_save_and_load(tmp_path):
    path = str(tmp_path / "out.yaml")
    records = (WaypointRecord(x=1.0, y=2.0, yaw=0.5, stamp=3.0, position_std_m=0.7),)
    save_records(path, records)
    assert load_existing_records(path) == records
    assert yaml.safe_load((tmp_path / "out.yaml").read_text())["waypoints"][0]["position_std_m"] == 0.7


def test_saved_points_keep_the_arrival_action_fields_across_a_reload(tmp_path):
    """gamepad_waypoints が resume_file を読み直して書き直しても、後から足した行動の欄を落とさない（Issue #108）。"""
    path = str(tmp_path / "gamepad_actions.yaml")
    records = (
        WaypointRecord(x=1.0, y=2.0, yaw=0.0, stamp=1.0),
        WaypointRecord(x=3.0, y=4.0, yaw=0.5, stamp=2.0, arrival_action=2, wait_s=5.0),
        WaypointRecord(x=5.0, y=6.0, yaw=1.0, stamp=3.0, arrival_action=1, align_heading=True, heading_rad=1.2),
    )
    save_records(path, records)
    assert load_existing_records(path) == records


def test_a_default_registered_point_writes_none_of_the_new_fields(tmp_path):
    path = tmp_path / "gamepad_default.yaml"
    save_records(str(path), (WaypointRecord(x=1.0, y=2.0, yaw=0.0, stamp=1.0),))
    entry = yaml.safe_load(path.read_text())["waypoints"][0]
    assert set(entry) == {"x", "y", "yaw", "stamp"}
