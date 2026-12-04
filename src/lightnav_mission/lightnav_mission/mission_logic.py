"""ミッション状態機械・到達判定・不動検知（ROS 非依存の純関数）。"""

import math
from dataclasses import dataclass
from enum import Enum
from itertools import pairwise

# lightnav_msgs/Waypoint の ARRIVAL_* と同じ値（ROS 非依存に保つため写しを持ち、試験で一致を確かめる）
ARRIVAL_PASS = 0
ARRIVAL_STOP = 1
ARRIVAL_WAIT = 2
ARRIVAL_PAUSE = 3
ARRIVAL_MANUAL = 4
KNOWN_ARRIVAL_ACTIONS = (ARRIVAL_PASS, ARRIVAL_STOP, ARRIVAL_WAIT, ARRIVAL_PAUSE, ARRIVAL_MANUAL)
MAX_WAIT_S = 600.0
# 手動区間から自動に戻るのを拒む自己位置の状態（lightnav_msgs/LocalizationStatus の state と同じ番号。試験で一致を確かめる）
LOCALIZATION_STATES_REFUSING_MANUAL_RESUME = {0: "INITIALIZING", 4: "LOST", 5: "INPUT_STALE"}
LOCALIZATION_STATE_UNKNOWN = 255  # 自己位置の状態を未受信（feedback の localization_state と同じ値）


class MissionState(str, Enum):
    IDLE = "IDLE"
    PLANNING = "PLANNING"
    FOLLOWING = "FOLLOWING"
    PAUSED = "PAUSED"
    ALIGNING = "ALIGNING"  # 到着した点で向き合わせ中（controller がその場で回る）
    WAITING = "WAITING"  # 到着した点で待機中
    MANUAL = "MANUAL"  # 手動区間: 止まって経路を出さず、パッドの手動に任せている。resume_manual で次の点へ


class MissionEvent(str, Enum):
    GOAL_ACCEPTED = "GOAL_ACCEPTED"
    PLAN_SUCCEEDED = "PLAN_SUCCEEDED"
    PLAN_FAILED = "PLAN_FAILED"
    PAUSE = "PAUSE"
    RESUME = "RESUME"
    FINAL_REACHED = "FINAL_REACHED"
    ALIGN_STARTED = "ALIGN_STARTED"
    ALIGN_RESUMED = "ALIGN_RESUMED"  # 向き合わせ中の pause からの resume: 向き合わせをやり直す
    WAIT_STARTED = "WAIT_STARTED"
    WAIT_RESUMED = "WAIT_RESUMED"  # 待機中の pause からの resume: 残りの待機に戻る
    ARRIVAL_COMPLETED = "ARRIVAL_COMPLETED"  # 到着時の行動が済み、次の区間を計画する
    MANUAL_STARTED = "MANUAL_STARTED"  # MANUAL の点に着いて止まった（向き合わせがあれば回り終えた）
    MANUAL_RESUMED = "MANUAL_RESUMED"  # 手動区間を抜けて、今の位置から次の点へ計画する
    CANCEL = "CANCEL"
    ABORT = "ABORT"


_TRANSITIONS = {
    (MissionState.IDLE, MissionEvent.GOAL_ACCEPTED): MissionState.PLANNING,
    # 2 つ目の goal は 1 つ目を preempt する
    (MissionState.PLANNING, MissionEvent.GOAL_ACCEPTED): MissionState.PLANNING,
    (MissionState.FOLLOWING, MissionEvent.GOAL_ACCEPTED): MissionState.PLANNING,
    (MissionState.PAUSED, MissionEvent.GOAL_ACCEPTED): MissionState.PLANNING,
    (MissionState.PLANNING, MissionEvent.PLAN_SUCCEEDED): MissionState.FOLLOWING,
    (MissionState.PLANNING, MissionEvent.PLAN_FAILED): MissionState.IDLE,
    (MissionState.FOLLOWING, MissionEvent.PAUSE): MissionState.PAUSED,
    (MissionState.PLANNING, MissionEvent.PAUSE): MissionState.PAUSED,
    (MissionState.PAUSED, MissionEvent.RESUME): MissionState.PLANNING,
    (MissionState.FOLLOWING, MissionEvent.FINAL_REACHED): MissionState.IDLE,
    (MissionState.ALIGNING, MissionEvent.FINAL_REACHED): MissionState.IDLE,
    (MissionState.WAITING, MissionEvent.FINAL_REACHED): MissionState.IDLE,
    # 到着時の行動: 止まる → 向き合わせ → 待機 → 次の区間の計画
    (MissionState.FOLLOWING, MissionEvent.ALIGN_STARTED): MissionState.ALIGNING,
    (MissionState.FOLLOWING, MissionEvent.WAIT_STARTED): MissionState.WAITING,
    (MissionState.ALIGNING, MissionEvent.WAIT_STARTED): MissionState.WAITING,
    (MissionState.FOLLOWING, MissionEvent.ARRIVAL_COMPLETED): MissionState.PLANNING,
    (MissionState.ALIGNING, MissionEvent.ARRIVAL_COMPLETED): MissionState.PLANNING,
    (MissionState.WAITING, MissionEvent.ARRIVAL_COMPLETED): MissionState.PLANNING,
    (MissionState.ALIGNING, MissionEvent.PAUSE): MissionState.PAUSED,
    (MissionState.WAITING, MissionEvent.PAUSE): MissionState.PAUSED,
    (MissionState.PAUSED, MissionEvent.ALIGN_RESUMED): MissionState.ALIGNING,
    (MissionState.PAUSED, MissionEvent.WAIT_RESUMED): MissionState.WAITING,
    (MissionState.ALIGNING, MissionEvent.GOAL_ACCEPTED): MissionState.PLANNING,
    (MissionState.WAITING, MissionEvent.GOAL_ACCEPTED): MissionState.PLANNING,
    # 手動区間（Issue #108 PR 3）。MANUAL の pause は遷移しない（pause サービスが理由つきで断るか、受け付けた resume_manual を取り消す）
    (MissionState.FOLLOWING, MissionEvent.MANUAL_STARTED): MissionState.MANUAL,
    (MissionState.ALIGNING, MissionEvent.MANUAL_STARTED): MissionState.MANUAL,
    # 着いた直後（手動区間に入る前の 1 tick）の pause からの resume: 手動区間に入り直す（飛ばさない）
    (MissionState.PAUSED, MissionEvent.MANUAL_STARTED): MissionState.MANUAL,
    (MissionState.MANUAL, MissionEvent.MANUAL_RESUMED): MissionState.PLANNING,
    (MissionState.MANUAL, MissionEvent.FINAL_REACHED): MissionState.IDLE,
    (MissionState.MANUAL, MissionEvent.GOAL_ACCEPTED): MissionState.PLANNING,
}
_TERMINATING_EVENTS = (MissionEvent.CANCEL, MissionEvent.ABORT)


def next_state(state: MissionState, event: MissionEvent) -> MissionState:
    """遷移表に無い組み合わせは現状維持（無視）。CANCEL / ABORT はどこからでも IDLE。"""
    if event in _TERMINATING_EVENTS:
        return MissionState.IDLE
    return _TRANSITIONS.get((state, event), state)


def should_replan_on_large_correction(
    state: MissionState, is_large_correction: bool, is_replan_enabled: bool
) -> bool:
    return is_replan_enabled and is_large_correction and state is MissionState.FOLLOWING


def effective_arrival_radius_m(
    waypoint_radius_m: float,
    is_final: bool,
    default_arrival_radius_m: float,
    final_arrival_radius_m: float,
) -> float:
    if waypoint_radius_m > 0.0:
        return waypoint_radius_m
    return final_arrival_radius_m if is_final else default_arrival_radius_m


def effective_arrival_action(arrival_action: int, is_final: bool) -> int:
    """最後の点の PASS は STOP に読み替える（Issue #108、ユーザー決定）。"""
    if is_final and arrival_action == ARRIVAL_PASS:
        return ARRIVAL_STOP
    return arrival_action


def is_stopping_arrival(arrival_action: int, align_heading: bool, is_final: bool) -> bool:
    """止まらずに次の区間へ抜けるのは、向き合わせの無い中間点の PASS だけ。"""
    return align_heading or effective_arrival_action(arrival_action, is_final) != ARRIVAL_PASS


def segment_end_index(waypoints, start_index: int) -> int:
    """start_index 以降で最初の「止まる点」（無ければ最後の点）の番号。

    経路はこの点で終わらせる。controller の減速は経路の終わりにしか効かないので、止まる点の先まで
    一続きに計画すると、巡航速度のまま点の手前で急停止してしまう。最後の点は必ず止まる点なので、
    全点が PASS の goal は 1 区間（従来と同じ）になる。
    """
    last_index = len(waypoints) - 1
    for index in range(start_index, last_index):
        waypoint = waypoints[index]
        if is_stopping_arrival(waypoint.arrival_action, waypoint.align_heading, is_final=False):
            return index
    return last_index


def _is_finite_number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def find_waypoint_problem(waypoint) -> str | None:
    """Waypoint（または同じ欄を持つ WaypointRecord）の契約違反の理由。無ければ None。

    PASS と align_heading の組み合わせは、最後の点でも拒否する（最後の PASS は STOP に読み替えるが、
    書いた人の意図が曖昧なため）。profile は契約として正しいので、ここでは通す。
    """
    if not (_is_finite_number(waypoint.x) and _is_finite_number(waypoint.y)):
        return "x と y は有限でなければならない"
    if not _is_finite_number(waypoint.arrival_radius_m) or waypoint.arrival_radius_m < 0.0:
        return "arrival_radius_m は 0 以上の有限値でなければならない"
    if waypoint.arrival_action not in KNOWN_ARRIVAL_ACTIONS:
        return f"arrival_action {waypoint.arrival_action} は未知"
    if not _is_finite_number(waypoint.wait_s) or not 0.0 <= waypoint.wait_s <= MAX_WAIT_S:
        return f"wait_s は 0 以上 {MAX_WAIT_S:g} 以下の有限値でなければならない（{waypoint.wait_s}）"
    if waypoint.align_heading and waypoint.arrival_action == ARRIVAL_PASS:
        return "align_heading は ARRIVAL_PASS と両立しない（止まらずに向きは合わせられない）"
    if waypoint.align_heading and not _is_finite_number(waypoint.heading_rad):
        return "align_heading のとき heading_rad は有限でなければならない"
    return None


def find_unsupported_feature(waypoint) -> str | None:
    """契約としては正しいが、この版の mission がまだ実行できない指定の理由。無ければ None。"""
    if waypoint.profile:
        return f"profile {waypoint.profile!r} は未対応（Issue #108 の PR 2 で対応）"
    return None


# pause サービスを受け付ける状態（PAUSED は念押しの再送。resume 直後の pause でも再開させない）
PAUSABLE_STATES = frozenset({
    MissionState.FOLLOWING, MissionState.PLANNING, MissionState.PAUSED, MissionState.ALIGNING, MissionState.WAITING})


class PauseDecision(Enum):
    PAUSE = "pause"  # 一時停止の要求を立てる
    CANCEL_MANUAL_RESUME = "cancel_manual_resume"  # MANUAL で、まだ抜けていない resume_manual の要求を取り消す
    REFUSE = "refuse"


def decide_pause(state: MissionState, is_manual_resume_requested: bool) -> PauseDecision:
    """pause サービスへの答え。

    MANUAL では止まっていて経路も出していないので断る。ただし resume_manual を受け付けてまだ抜けていない
    （次の tick を待っている）ときは、その要求を取り消す。断ると、そのあと抜けて走り出してしまう（Y が効かない）。
    """
    if state in PAUSABLE_STATES:
        return PauseDecision.PAUSE
    if state is MissionState.MANUAL and is_manual_resume_requested:
        return PauseDecision.CANCEL_MANUAL_RESUME
    return PauseDecision.REFUSE


def find_manual_resume_refusal(
    state: MissionState,
    localization_state: int,
    is_localization_status_subscribed: bool,
    is_pose_fresh: bool,
    has_next_waypoint: bool,
) -> str | None:
    """手動区間から自動に戻すのを断る理由。戻してよければ None。

    次の点が無い（最後の点の MANUAL）ときは計画しないので、自己位置は問わない。
    自己位置の状態を購読していない設定（localization_status_topic が空）では、状態は見ずに姿勢の新しさだけを見る。
    """
    if state is not MissionState.MANUAL:
        return f"手動区間（MANUAL）ではない（今は {state.value}）"
    if not has_next_waypoint:
        return None
    if is_localization_status_subscribed:
        if localization_state == LOCALIZATION_STATE_UNKNOWN:
            return "自己位置の状態をまだ受信していない"
        refusing_name = LOCALIZATION_STATES_REFUSING_MANUAL_RESUME.get(localization_state)
        if refusing_name is not None:
            return f"自己位置が {refusing_name}。次の点への経路を作れない"
    if not is_pose_fresh:
        return "姿勢（/lightnav/pose）が届いていないか古い。次の点への経路を作れない"
    return None


def find_goal_problem(waypoints, start_index: int) -> str | None:
    """goal を受け付けない理由（どの点かを含む）。受け付けるなら None。"""
    if len(waypoints) == 0:
        return "waypoints が空"
    if start_index >= len(waypoints):
        return f"start_index {start_index} が waypoint 数 {len(waypoints)} 以上"
    for index, waypoint in enumerate(waypoints):
        problem = find_waypoint_problem(waypoint) or find_unsupported_feature(waypoint)
        if problem:
            return f"waypoints[{index}]: {problem}"
    return None


def has_elapsed(start_s: float, now_s: float, duration_s: float) -> bool:
    return now_s - start_s >= duration_s


def advance_waypoint_index(
    current_index: int,
    waypoint_count: int,
    distance_to_current_m: float,
    arrival_radius_m: float,
    closest_index: int | None,
    current_path_index: int,
    pass_index_margin: int,
) -> int:
    """到達判定。距離条件、または経路インデックス通過条件で 1 つ進める。戻らない。

    最終ウェイポイントは距離条件のみ。進めた結果が waypoint_count なら全点到達。
    """
    is_final = current_index == waypoint_count - 1
    is_within_radius = distance_to_current_m < arrival_radius_m
    has_passed = (
        not is_final
        and closest_index is not None
        and closest_index > current_path_index + pass_index_margin
    )
    if is_within_radius or has_passed:
        return current_index + 1
    return current_index


@dataclass(frozen=True)
class NoMotionTracker:
    """指令中の不動検知の状態（不変。update が新しい値を返す）。"""

    start_stamp_s: float | None = None
    start_x: float = 0.0
    start_y: float = 0.0


def update_no_motion(
    tracker: NoMotionTracker,
    now_s: float,
    x: float,
    y: float,
    commanded_linear_mps: float,
    v_progress_min: float,
    no_motion_timeout_s: float,
    no_motion_distance_m: float,
) -> tuple[NoMotionTracker, bool]:
    """commanded_linear_mps > v_progress_min が timeout 続き、移動が閾値未満なら True。"""
    if commanded_linear_mps <= v_progress_min:
        return NoMotionTracker(), False
    if tracker.start_stamp_s is None:
        return NoMotionTracker(now_s, x, y), False
    if math.hypot(x - tracker.start_x, y - tracker.start_y) >= no_motion_distance_m:
        # 動いているので窓を張り直す
        return NoMotionTracker(now_s, x, y), False
    return tracker, now_s - tracker.start_stamp_s >= no_motion_timeout_s


def validate_plan_response(
    pose_count: int, waypoint_indices, expected_waypoint_count: int
) -> str | None:
    """PlanPath 応答の整合性を検証する。問題があれば理由、無ければ None。"""
    if pose_count == 0:
        return "経路が空"
    if len(waypoint_indices) != expected_waypoint_count:
        return f"waypoint_indices の長さ {len(waypoint_indices)} が waypoint 数 {expected_waypoint_count} と違う"
    if any(not 0 <= path_index < pose_count for path_index in waypoint_indices):
        return "waypoint_indices が経路の範囲外"
    if any(later < earlier for earlier, later in pairwise(waypoint_indices)):
        return "waypoint_indices が単調でない"
    return None


def wrap_angle_rad(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def quaternion_from_yaw(yaw_rad: float) -> tuple[float, float, float, float]:
    """z 軸まわりの回転の (x, y, z, w)。向き合わせの経路の姿勢に使う（controller は最後の姿勢の yaw を読む）。"""
    half_angle_rad = wrap_angle_rad(yaw_rad) / 2.0
    return 0.0, 0.0, math.sin(half_angle_rad), math.cos(half_angle_rad)
