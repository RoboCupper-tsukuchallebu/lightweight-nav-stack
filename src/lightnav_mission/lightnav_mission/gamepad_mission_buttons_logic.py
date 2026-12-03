"""gamepad_mission_buttons の判定（ROS 非依存）。ボタン番号の検査と、/joy の 2 通から何をするかの判定。"""

import math
from collections.abc import Sequence
from enum import Enum

from lightnav_mission.gamepad_waypoints_logic import (
    GamepadConfigurationError,
    detect_press,
    is_button_pressed,
)

# 既存の操作が使うボタン（Issue #108、2026-12-03 の確認）: 0 = A（デッドマン）、4 = LB・5 = RB（gamepad_waypoints）、
# 6 = Back（モーター無効）、7 = Start（モーター有効）。tsukuchalle_drivers の teleop_twist_joy.yaml・diff_drive.yaml と
# gamepad_waypoints の既定の写しで、ずれは自動では見つからない。
DEFAULT_RESERVED_BUTTONS = (0, 4, 5, 6, 7)
DEFAULT_PAUSE_BUTTON = 3  # Y
DEFAULT_RESUME_MANUAL_BUTTON = 2  # X


class ButtonCommand(Enum):
    NONE = "none"
    PAUSE = "pause"
    RESUME_MANUAL = "resume_manual"
    BOTH_PRESSED = "both_pressed"  # 同じ通で両方を押した: どちらも実行しない


def validate_mission_buttons(
    pause_button: int, resume_manual_button: int, reserved_buttons: Sequence[int]
) -> None:
    """2 つのボタンが、使える番号で、互いにも既存の操作とも重ならないことを確かめる。"""
    named_buttons = (("pause_button", pause_button), ("resume_manual_button", resume_manual_button))
    for name, button in named_buttons:
        if button < 0:
            raise GamepadConfigurationError(f"{name} は 0 以上でなければならない: {button}")
    if pause_button == resume_manual_button:
        raise GamepadConfigurationError(
            f"pause_button と resume_manual_button が同じ番号: {pause_button}")
    for name, button in named_buttons:
        if button in reserved_buttons:
            raise GamepadConfigurationError(
                f"{name}={button} は既存の操作が使う番号（reserved_buttons={list(reserved_buttons)}）")


def validate_response_timeout(response_timeout_s: float) -> None:
    if not math.isfinite(response_timeout_s) or response_timeout_s <= 0.0:
        raise GamepadConfigurationError(f"response_timeout_s は正の有限値でなければならない: {response_timeout_s}")


def decide_button_command(
    previous_buttons: Sequence[int] | None,
    current_buttons: Sequence[int],
    pause_button: int,
    resume_manual_button: int,
) -> ButtonCommand:
    """押した瞬間だけを命令にする。最初の 1 通（previous が None）は基準にするだけで、何もしない。

    片方を押した瞬間にもう片方も押されていれば（同時に押した、または押したまま押した）、どちらも実行しない。
    """
    if previous_buttons is None:
        return ButtonCommand.NONE
    is_pause = detect_press(previous_buttons, current_buttons, pause_button)
    is_resume_manual = detect_press(previous_buttons, current_buttons, resume_manual_button)
    if not (is_pause or is_resume_manual):
        return ButtonCommand.NONE
    if is_button_pressed(current_buttons, pause_button) and is_button_pressed(current_buttons, resume_manual_button):
        return ButtonCommand.BOTH_PRESSED
    if is_pause:
        return ButtonCommand.PAUSE
    return ButtonCommand.RESUME_MANUAL
