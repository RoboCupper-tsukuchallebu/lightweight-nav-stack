"""gamepad_mission_buttons の判定（ROS 非依存）の試験。"""

import pytest
from lightnav_mission.gamepad_mission_buttons_logic import (
    DEFAULT_PAUSE_BUTTON,
    DEFAULT_RESERVED_BUTTONS,
    DEFAULT_RESUME_MANUAL_BUTTON,
    ButtonCommand,
    decide_button_command,
    validate_mission_buttons,
    validate_response_timeout,
)
from lightnav_mission.gamepad_waypoints_logic import GamepadConfigurationError

BUTTON_COUNT = 11
PAUSE = DEFAULT_PAUSE_BUTTON
RESUME_MANUAL = DEFAULT_RESUME_MANUAL_BUTTON


def buttons(*pressed):
    return tuple(1 if index in pressed else 0 for index in range(BUTTON_COUNT))


def decide(previous, current):
    return decide_button_command(previous, current, PAUSE, RESUME_MANUAL)


def test_defaults_are_y_for_pause_and_x_for_resume_manual_and_reserve_the_existing_buttons():
    assert (PAUSE, RESUME_MANUAL) == (3, 2)
    assert DEFAULT_RESERVED_BUTTONS == (0, 4, 5, 6, 7)  # A・LB・RB・Back・Start
    validate_mission_buttons(PAUSE, RESUME_MANUAL, DEFAULT_RESERVED_BUTTONS)


def test_the_first_message_is_only_a_baseline():
    assert decide(None, buttons(PAUSE)) is ButtonCommand.NONE
    assert decide(None, buttons(RESUME_MANUAL)) is ButtonCommand.NONE


def test_a_rising_edge_of_y_pauses_and_of_x_resumes_manual():
    assert decide(buttons(), buttons(PAUSE)) is ButtonCommand.PAUSE
    assert decide(buttons(), buttons(RESUME_MANUAL)) is ButtonCommand.RESUME_MANUAL


@pytest.mark.parametrize("held", [PAUSE, RESUME_MANUAL])
def test_holding_a_button_does_nothing_more(held):
    assert decide(buttons(held), buttons(held)) is ButtonCommand.NONE


def test_releasing_does_nothing():
    assert decide(buttons(PAUSE), buttons()) is ButtonCommand.NONE


def test_pressing_both_together_pauses_and_does_not_resume():
    """Y は操作者の一時停止なので、X と同時でも捨てない。走り出す X は実行しない。"""
    assert decide(buttons(), buttons(PAUSE, RESUME_MANUAL)) is ButtonCommand.PAUSE


def test_pressing_y_while_x_is_held_pauses():
    """X で走り出したあと、X を握ったまま Y を押しても止まる。"""
    assert decide(buttons(RESUME_MANUAL), buttons(RESUME_MANUAL, PAUSE)) is ButtonCommand.PAUSE


def test_pressing_x_while_y_is_held_is_suppressed():
    """Y を押している間は、走り出す X を実行しない。"""
    assert decide(buttons(PAUSE), buttons(PAUSE, RESUME_MANUAL)) is ButtonCommand.RESUME_MANUAL_SUPPRESSED


def test_other_buttons_including_the_deadman_do_not_matter():
    assert decide(buttons(), buttons(0, 4, 5, 6, 7)) is ButtonCommand.NONE
    assert decide(buttons(0), buttons(0, PAUSE)) is ButtonCommand.PAUSE  # デッドマンを押したままでも Y は効く


def test_a_short_button_array_means_not_pressed():
    assert decide((0, 0), (1, 1)) is ButtonCommand.NONE


@pytest.mark.parametrize("pause_button, resume_manual_button, reserved_buttons, expected", [
    (-1, 2, (), "pause_button"),
    (3, -1, (), "resume_manual_button"),
    (3, 3, (), "同じ"),
    (0, 2, DEFAULT_RESERVED_BUTTONS, "pause_button=0"),
    (3, 5, DEFAULT_RESERVED_BUTTONS, "resume_manual_button=5"),
    (3, 2, (2,), "resume_manual_button=2"),
])
def test_unsafe_button_numbers_are_refused(pause_button, resume_manual_button, reserved_buttons, expected):
    with pytest.raises(GamepadConfigurationError, match=expected):
        validate_mission_buttons(pause_button, resume_manual_button, reserved_buttons)


@pytest.mark.parametrize("timeout_s", [0.0, -1.0, float("nan"), float("inf")])
def test_a_response_timeout_must_be_positive_and_finite(timeout_s):
    with pytest.raises(GamepadConfigurationError):
        validate_response_timeout(timeout_s)
