"""gamepad_waypoints の判定（ROS 非依存）。ボタンの押した瞬間の検出と、登録してよいかの判定。"""

import math
from collections.abc import Sequence
from dataclasses import dataclass

# lightnav_msgs/LocalizationStatus の state 定数と同じ番号（試験が msg の定数との一致を確かめる）。
LOCALIZATION_STATE_NAMES = {
    0: "INITIALIZING",
    1: "TRACKING",
    2: "GPS_ONLY",
    3: "ODOM_ONLY",
    4: "LOST",
    5: "INPUT_STALE",
}
LOCALIZATION_MODE_NAMES = {0: "LOCALIZATION", 1: "MAPPING"}
DEFAULT_ALLOWED_STATES = ("TRACKING", "ODOM_ONLY", "GPS_ONLY")
# 既存のノードが使うボタン（tsukuchalle_drivers の teleop_twist_joy.yaml と diff_drive.yaml）:
# 0 = A（デッドマン）、6 = Back（モーター無効）、7 = Start（モーター有効）。
DEFAULT_RESERVED_BUTTONS = (0, 6, 7)
EXPECTED_FRAME_ID = "map"


class GamepadConfigurationError(ValueError):
    """パラメータが安全に使えない値のとき、起動前に投げる。"""


@dataclass(frozen=True)
class RegistrationContext:
    """登録の可否を決めるための、今の入力の状態。None は「まだ受信していない」。"""

    pose_frame_id: str | None
    pose_values: tuple[float, float, float] | None  # x, y, yaw
    seconds_since_pose: float | None
    localization_state: int | None
    localization_mode: int | None
    seconds_since_status: float | None


def parse_allowed_states(state_names: Sequence[str]) -> frozenset[int]:
    """状態名の列を番号の集合にする。空・未知の名前は起動を止める。"""
    if not state_names:
        raise GamepadConfigurationError("allowed_states は 1 つ以上の状態名でなければならない")
    numbers_by_name = {name: number for number, name in LOCALIZATION_STATE_NAMES.items()}
    unknown = [name for name in state_names if name not in numbers_by_name]
    if unknown:
        raise GamepadConfigurationError(
            f"allowed_states に未知の状態がある: {unknown}（使える値: {sorted(numbers_by_name)}）")
    return frozenset(numbers_by_name[name] for name in state_names)


def validate_buttons(
    register_button: int, undo_button: int, reserved_buttons: Sequence[int]
) -> None:
    """登録と取り消しのボタンが、使える番号で、互いにも既存の操作とも重ならないことを確かめる。"""
    named_buttons = (("register_button", register_button), ("undo_button", undo_button))
    for name, button in named_buttons:
        if button < 0:
            raise GamepadConfigurationError(f"{name} は 0 以上でなければならない: {button}")
    if register_button == undo_button:
        raise GamepadConfigurationError(
            f"register_button と undo_button が同じ番号: {register_button}")
    for name, button in named_buttons:
        if button in reserved_buttons:
            raise GamepadConfigurationError(
                f"{name}={button} は既存の操作が使う番号（reserved_buttons={list(reserved_buttons)}）")


def validate_timeouts(pose_timeout_s: float, status_timeout_s: float) -> None:
    for name, value in (("pose_timeout_s", pose_timeout_s), ("status_timeout_s", status_timeout_s)):
        if not math.isfinite(value) or value <= 0.0:
            raise GamepadConfigurationError(f"{name} は正の有限値でなければならない: {value}")


def position_std_from_covariance(covariance: Sequence[float]) -> float | None:
    """Odometry の 6x6 共分散（行優先）の x・y の分散から、位置の標準偏差（大きい方）。使えなければ None。

    共分散が大きくても登録は拒まない（座標と一緒に残して、あとで使う側が判断する）。
    """
    if len(covariance) < 8:
        return None
    variances = (covariance[0], covariance[7])
    if not all(math.isfinite(variance) and variance >= 0.0 for variance in variances):
        return None
    return math.sqrt(max(variances))


def is_button_pressed(buttons: Sequence[int], index: int) -> bool:
    """配列の長さが足りないときは「押されていない」。"""
    return 0 <= index < len(buttons) and buttons[index] != 0


def detect_press(
    previous_buttons: Sequence[int], current_buttons: Sequence[int], index: int
) -> bool:
    """押した瞬間（離れた状態から押された状態への変化）だけ真。押しっぱなしでは真にならない。"""
    return (not is_button_pressed(previous_buttons, index)) and is_button_pressed(
        current_buttons, index)


def describe_localization(state: int | None, mode: int | None) -> str:
    state_name = LOCALIZATION_STATE_NAMES.get(state, "未受信" if state is None else f"不明({state})")
    mode_name = LOCALIZATION_MODE_NAMES.get(mode, "未受信" if mode is None else f"不明({mode})")
    return f"state={state_name}, mode={mode_name}"


def find_registration_rejection(
    context: RegistrationContext,
    allowed_states: frozenset[int],
    pose_timeout_s: float,
    status_timeout_s: float,
) -> str:
    """登録してはいけない理由を返す。登録してよければ空文字。"""
    if context.pose_values is None or context.seconds_since_pose is None:
        return "位置（/lightnav/localization/odom）をまだ受信していない"
    if context.seconds_since_pose > pose_timeout_s:
        return f"位置が古い（{context.seconds_since_pose:.1f} s 前。上限 {pose_timeout_s:.1f} s）"
    if context.pose_frame_id != EXPECTED_FRAME_ID:
        return f"位置の frame_id が {EXPECTED_FRAME_ID} でない: {context.pose_frame_id!r}"
    if not all(math.isfinite(value) for value in context.pose_values):
        return "位置に非有限値がある"
    if context.localization_state is None or context.seconds_since_status is None:
        return "自己位置の状態（localization/status）をまだ受信していない"
    if context.seconds_since_status > status_timeout_s:
        return (f"自己位置の状態が古い（{context.seconds_since_status:.1f} s 前。"
                f"上限 {status_timeout_s:.1f} s）")
    if context.localization_state not in allowed_states:
        description = describe_localization(context.localization_state, context.localization_mode)
        return f"この状態では登録しない（{description}）"
    return ""
