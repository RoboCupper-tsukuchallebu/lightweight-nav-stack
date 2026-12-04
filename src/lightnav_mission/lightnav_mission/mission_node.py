"""lightnav_mission のノード（lifecycle）。判定ロジックは mission_logic の純関数に委譲する。"""

import math
import random
import threading
import time
from dataclasses import dataclass, replace
from enum import Enum

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from lightnav_mission.mission_logic import (
    ARRIVAL_MANUAL,
    ARRIVAL_PAUSE,
    ARRIVAL_WAIT,
    LOCALIZATION_STATE_UNKNOWN,
    MissionEvent,
    MissionState,
    NoMotionTracker,
    PauseDecision,
    advance_waypoint_index,
    decide_pause,
    effective_arrival_action,
    effective_arrival_radius_m,
    find_goal_problem,
    find_manual_resume_refusal,
    has_elapsed,
    is_stopping_arrival,
    next_state,
    quaternion_from_yaw,
    segment_end_index,
    should_replan_on_large_correction,
    update_no_motion,
    validate_plan_response,
)
from lightnav_msgs.action import FollowWaypoints
from lightnav_msgs.msg import FollowStatus, LocalizationStatus, PathWithId
from lightnav_msgs.srv import PlanPath

GLOBAL_FRAME_ID = "map"
MAX_SESSION_ID = 2**32 - 1

PARAMETER_DEFAULTS = {
    "pose_topic": "/lightnav/pose",
    "localization_status_topic": "/lightnav/localization/status",
    "replan_on_large_correction": True,
    "default_arrival_radius_m": 1.0,
    "final_arrival_radius_m": 0.5,
    "pass_index_margin": 5,
    "tick_hz": 10.0,
    "pose_timeout_s": 0.5,
    "plan_timeout_s": 5.0,
    "v_progress_min": 0.1,
    "no_motion_timeout_s": 5.0,
    "no_motion_distance_m": 0.1,
}
READ_ONLY_PARAMETERS = {"pose_topic", "localization_status_topic", "tick_hz"}
NON_NEGATIVE_PARAMETERS = ("pass_index_margin", "v_progress_min")
POSITIVE_PARAMETERS = (
    "default_arrival_radius_m", "final_arrival_radius_m", "tick_hz",
    "pose_timeout_s", "plan_timeout_s", "no_motion_timeout_s", "no_motion_distance_m",
)


class ArrivalOutcome(Enum):
    RUNNING = "running"  # まだ向き合わせ中、または待機中
    COMPLETED = "completed"  # 到着時の行動が済んだ（次の区間の計画、または最後の点なら完了へ）
    PAUSED = "paused"  # PAUSE の行動で PAUSED に入った
    MANUAL = "manual"  # MANUAL の行動で手動区間に入った


@dataclass(frozen=True)
class ArrivalProgress:
    """到着した点で止まって、向き合わせ → 待機・一時停止をしている間の進み具合（不変。tick が新しい値を返す）。"""

    waypoint_index: int  # 着いた点の番号（feedback の current_waypoint_index に出す）
    action: int  # 最後の PASS を STOP に読み替えたあとの arrival_action
    wait_s: float  # 待つ秒数（pause から戻ったときは残りの秒数）
    heading_rad: float | None  # None = 向き合わせなし
    phase_started_s: float  # 向き合わせ、または待機を始めた時刻
    is_turning: bool  # 向き合わせが済むまで True
    reported_follow_state: int | None = None  # 向き合わせ中に最後にログへ出した controller の状態

    def suspended(self, now_s: float) -> "ArrivalProgress | None":
        """pause で止めるときの、あとで続ける分。続けるものが無ければ None。

        向き合わせ中ならやり直す（回り終えていないので、飛ばさない）。待機中なら残りの秒数を持つ。
        手動区間に入る前（着いた直後の 1 tick）なら、resume で手動区間に入り直す（手動区間を飛ばさない）。
        """
        if self.is_turning or self.action == ARRIVAL_MANUAL:
            return self
        if self.action != ARRIVAL_WAIT or self.wait_s <= 0.0:
            return None
        return replace(self, wait_s=max(0.0, self.wait_s - (now_s - self.phase_started_s)))



class MissionNode(LifecycleNode):
    def __init__(self, **node_kwargs):
        super().__init__("lightnav_mission", **node_kwargs)
        self._session_id = random.randint(1, MAX_SESSION_ID)  # 0 は無効
        self._path_id = 0
        self._state = MissionState.IDLE
        self._goal_generation = 0
        self._generation_lock = threading.Lock()
        self._is_pause_requested = False
        self._is_manual_resume_requested = False  # 手動区間を抜ける要求（resume_manual、MANUAL 中の resume）
        self._is_manual_at_final_waypoint = False  # 今の手動区間が最後の点（抜けたら計画せずに完了）
        self._latest_pose: PoseStamped | None = None
        self._latest_pose_time_s = 0.0
        self._latest_follow_status: FollowStatus | None = None
        self._localization_state = LOCALIZATION_STATE_UNKNOWN
        self._is_large_correction_pending = False
        self._mission_parameters = {}
        self._mission_services, self._mission_subscriptions = [], []
        self._follow_status_time_s = 0.0
        self._was_large_correction = False
        for name, default in PARAMETER_DEFAULTS.items():
            descriptor = ParameterDescriptor(read_only=name in READ_ONLY_PARAMETERS)
            self.declare_parameter(name, default, descriptor)
        self._mission_parameters = {name: self.get_parameter(name).value for name in PARAMETER_DEFAULTS}
        self._pose_timeout_baseline = self._mission_parameters["pose_timeout_s"]
        self.add_pre_set_parameters_callback(self._log_descriptor_rejections)
        self.add_on_set_parameters_callback(self._validate_parameter_changes)
        self.add_post_set_parameters_callback(self._apply_parameter_changes)
        self._last_path_message: PathWithId | None = None

    def _log_descriptor_rejections(self, parameters):
        # descriptor による拒否は on_set より先に起こる。
        for parameter in parameters:
            if parameter.name in READ_ONLY_PARAMETERS:
                self.get_logger().warn(
                    f"parameter change rejected: {parameter.name}: read-only")
            elif (parameter.name in PARAMETER_DEFAULTS
                  and type(parameter.value) is not type(PARAMETER_DEFAULTS[parameter.name])):
                self.get_logger().warn(
                    f"parameter change rejected: {parameter.name}: incorrect type")
        return parameters

    def _parameter_error(self, values):
        for name in POSITIVE_PARAMETERS + NON_NEGATIVE_PARAMETERS:
            value = values[name]
            if not math.isfinite(value):
                return f"{name}: value must be finite (requested {value})"
            if value < 0 or (name in POSITIVE_PARAMETERS and value == 0):
                return f"{name}: value is outside the allowed range (requested {value})"
        if not values["pose_topic"]:
            return "pose_topic: must not be empty"
        return ""

    def _validate_parameter_changes(self, parameters):
        values = dict(self._mission_parameters)
        reason = ""
        for parameter in parameters:
            name, value = parameter.name, parameter.value
            if name == "use_sim_time" or name in READ_ONLY_PARAMETERS:
                reason = f"{name}: runtime changes are read-only"
            elif name in PARAMETER_DEFAULTS:
                if type(value) is not type(PARAMETER_DEFAULTS[name]):
                    reason = f"{name}: incorrect type"
                elif name == "pose_timeout_s" and not (
                    math.isfinite(self._pose_timeout_baseline)
                    and math.isfinite(value) and 0 < value <= self._pose_timeout_baseline
                ):
                    reason = (f"{name}: must be positive and finite and no greater than "
                              f"the startup value (startup {self._pose_timeout_baseline}, "
                              f"requested {value})")
                else:
                    values[name] = value
            if reason:
                break
        if not reason:
            reason = self._parameter_error(values)
        if reason:
            self.get_logger().warn(f"parameter change rejected: {reason}")
        return SetParametersResult(successful=not bool(reason), reason=reason)

    def _apply_parameter_changes(self, parameters):
        old_values = self._mission_parameters
        values = dict(old_values)
        for parameter in parameters:
            if parameter.name in PARAMETER_DEFAULTS:
                values[parameter.name] = parameter.value
        self._mission_parameters = values
        for parameter in parameters:
            if parameter.name in old_values and old_values[parameter.name] != parameter.value:
                self.get_logger().info(
                    f"parameter changed: {parameter.name} "
                    f"{old_values[parameter.name]} -> {parameter.value}")

    # ---- lifecycle ----

    def on_configure(self, previous_state) -> TransitionCallbackReturn:
        self._mission_parameters = {name: self.get_parameter(name).value for name in PARAMETER_DEFAULTS}
        reason = self._parameter_error(self._mission_parameters)
        if reason:
            self.get_logger().error(f"パラメータ不正: {reason}")
            return TransitionCallbackReturn.FAILURE

        group = ReentrantCallbackGroup()
        path_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        status_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._path_publisher = self.create_lifecycle_publisher(
            PathWithId, "/lightnav/path", path_qos)
        self._mission_subscriptions.append(self.create_subscription(
            PoseStamped, self._mission_parameters["pose_topic"], self._on_pose, 10,
            callback_group=group))
        self._mission_subscriptions.append(self.create_subscription(
            FollowStatus, "/lightnav/follow_status", self._on_follow_status, 10,
            callback_group=group))
        if self._mission_parameters["localization_status_topic"]:
            self._mission_subscriptions.append(self.create_subscription(
                LocalizationStatus, self._mission_parameters["localization_status_topic"],
                self._on_localization_status, status_qos, callback_group=group))
        self._plan_client = self.create_client(
            PlanPath, "/lightnav/planner/plan_path", callback_group=group)
        self._mission_services.append(self.create_service(
            Trigger, "/lightnav/mission/pause", self._on_pause, callback_group=group))
        self._mission_services.append(self.create_service(
            Trigger, "/lightnav/mission/resume", self._on_resume, callback_group=group))
        self._mission_services.append(self.create_service(
            Trigger, "/lightnav/mission/resume_manual", self._on_resume_manual, callback_group=group))
        self._action_server = ActionServer(
            self, FollowWaypoints, "/lightnav/mission/follow_waypoints",
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _handle: CancelResponse.ACCEPT,
            callback_group=group)
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, previous_state) -> TransitionCallbackReturn:
        # 実行中の goal を打ち切り、publisher が無効になる前に停止経路を出して IDLE に戻す
        with self._generation_lock:
            self._goal_generation += 1
            self._publish_path_locked()
            self._state = MissionState.IDLE
            self._is_pause_requested = False
            self._is_manual_resume_requested = False
        return super().on_deactivate(previous_state)

    def on_cleanup(self, previous_state) -> TransitionCallbackReturn:
        self._action_server.destroy()
        for service in list(self._mission_services):
            self.destroy_service(service)
        for subscription in list(self._mission_subscriptions):
            self.destroy_subscription(subscription)
        self.destroy_client(self._plan_client)
        self.destroy_publisher(self._path_publisher)
        self._mission_services, self._mission_subscriptions = [], []
        return TransitionCallbackReturn.SUCCESS

    # ---- 入力 ----

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_pose(self, message: PoseStamped) -> None:
        position = message.pose.position
        if math.isfinite(position.x) and math.isfinite(position.y):
            self._latest_pose = message
            self._latest_pose_time_s = self._now_s()

    def _on_follow_status(self, message: FollowStatus) -> None:
        if message.session_id == self._session_id and message.path_id == self._path_id:
            self._latest_follow_status = message
            self._follow_status_time_s = self._now_s()

    def _on_localization_status(self, message: LocalizationStatus) -> None:
        self._localization_state = message.state
        if message.is_large_correction and not self._was_large_correction:
            self._is_large_correction_pending = True  # 立ち上がりだけで再計画する
        self._was_large_correction = message.is_large_correction

    def _on_pause(self, request, response):
        # 状態と抜ける要求は、ループが手動区間を抜けるとき（_leave_manual_if_requested）と同じ lock の中で読む。
        # こうすると pause が見るのは「MANUAL で要求あり」（取り消す）か、抜けたあとの PLANNING（一時停止）のどちらかになる。
        with self._generation_lock:
            state = self._state
            decision = decide_pause(state, self._is_manual_resume_requested)
            if decision is PauseDecision.PAUSE:
                self._is_pause_requested = True  # PAUSED 中の再送や resume 直後の pause でも立てる（再開させない）
            elif decision is PauseDecision.CANCEL_MANUAL_RESUME:
                self._is_manual_resume_requested = False
        response.success = decision is not PauseDecision.REFUSE
        if decision is PauseDecision.PAUSE:
            response.message = ""
        elif decision is PauseDecision.CANCEL_MANUAL_RESUME:
            response.message = "手動区間から自動に戻す要求を取り消した（手動区間のまま止まっている）"
            self.get_logger().info(response.message)
        elif state is MissionState.MANUAL:
            response.message = (
                "手動区間（MANUAL）では pause しない（止まっていて経路を出していない）。"
                "自動に戻すのは resume_manual、やめるのは cancel")
        else:
            response.message = "実行中の goal が無い"
        return response

    def _on_resume(self, request, response):
        if self._state is MissionState.MANUAL:
            # ビューアの再開でも手動区間から戻せる（Issue #108 決定 2、仮）。resume_manual と同じ検査を通す
            return self._request_manual_resume(response)
        response.success = self._state is MissionState.PAUSED
        if response.success:
            self._is_pause_requested = False
        else:
            response.message = "PAUSED 中のみ resume できる"
        return response

    def _on_resume_manual(self, request, response):
        return self._request_manual_resume(response)

    def _request_manual_resume(self, response):
        """手動区間を抜ける要求を立てる。実際に抜ける（次の点へ計画する）のは goal のループ。"""
        with self._generation_lock:
            refusal = find_manual_resume_refusal(
                self._state, self._localization_state,
                bool(self._mission_parameters["localization_status_topic"]),
                self._is_pose_fresh(self._mission_parameters),
                not self._is_manual_at_final_waypoint)
            if refusal is None:
                self._is_manual_resume_requested = True
        response.success = refusal is None
        response.message = "" if refusal is None else refusal
        if refusal is None:
            self.get_logger().info("手動区間から自動に戻す要求を受けた")
        else:
            self.get_logger().warn(f"手動区間から自動に戻す要求を断った: {refusal}")
        return response

    def _on_goal(self, goal: FollowWaypoints.Goal) -> GoalResponse:
        if not self._is_active():
            self.get_logger().warn("goal を reject（非 active）")
            return GoalResponse.REJECT
        problem = find_goal_problem(goal.waypoints, goal.start_index)
        if problem:
            self.get_logger().warn(f"goal を reject（不正または未対応）: {problem}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _is_active(self) -> bool:
        return self._path_publisher.is_activated

    # ---- goal 実行 ----

    def _bump_generation(self) -> int:
        with self._generation_lock:
            self._goal_generation += 1
            return self._goal_generation

    def _is_current(self, generation: int) -> bool:
        return generation == self._goal_generation

    def _publish_path_locked(
        self, path: Path | None = None, indices=(), is_turn_in_place: bool = False
    ) -> None:
        """_generation_lock を持って呼ぶ。path_id の採番と出版を排他する。"""
        self._path_id += 1
        self._latest_follow_status = None
        message = PathWithId()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = GLOBAL_FRAME_ID
        message.session_id = self._session_id
        message.path_id = self._path_id
        message.path = path if path is not None else Path()
        message.path.header.frame_id = GLOBAL_FRAME_ID
        message.waypoint_indices = list(indices)
        message.is_turn_in_place = is_turn_in_place
        if self._path_publisher.is_activated:
            self._path_publisher.publish(message)
        self._last_path_message = message

    def _publish_if_current(self, generation, path=None, indices=(), is_turn_in_place=False) -> bool:
        with self._generation_lock:
            if not self._is_current(generation):
                return False
            self._publish_path_locked(path, indices, is_turn_in_place)
            return True

    def _transition_if_current(self, generation: int, event: MissionEvent) -> None:
        with self._generation_lock:
            if self._is_current(generation):
                self._state = next_state(self._state, event)

    def _finish(self, goal_handle, generation, is_success, message, reached_count):
        """終了処理。現行 goal のときだけ stop を出して IDLE に戻す（preempt 先を壊さない）。"""
        with self._generation_lock:
            if self._is_current(generation):
                self._publish_path_locked()
                self._state = next_state(self._state, MissionEvent.ABORT)
                self._is_manual_resume_requested = False
        result = FollowWaypoints.Result(
            success=is_success, message=message, reached_count=reached_count)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif is_success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _build_feedback(self, index, distance_m, is_not_moving, is_planning=False):
        status = self._latest_follow_status
        feedback = FollowWaypoints.Feedback()
        feedback.state = MissionState.PLANNING.value if is_planning else self._state.value
        feedback.current_waypoint_index = index
        feedback.distance_to_waypoint_m = float(distance_m)
        feedback.path_id = self._path_id
        feedback.localization_state = self._localization_state
        feedback.is_not_moving = is_not_moving
        feedback.follow_state = FollowStatus.NO_PATH
        feedback.active_layer = FollowStatus.LAYER_NONE
        if status is not None:
            feedback.follow_state = status.state
            feedback.active_layer = status.active_layer
            feedback.is_blocked = status.state == FollowStatus.BLOCKED
            feedback.is_stuck = status.is_stuck
        return feedback

    def _is_pose_fresh(self, parameters) -> bool:
        return (
            self._latest_pose is not None
            and self._now_s() - self._latest_pose_time_s <= parameters["pose_timeout_s"]
        )

    def _begin_plan(self, waypoints, index, parameters) -> "PendingPlan":
        """計画要求を作る。応答待ちは tick ごとに _poll_plan で行い、スレッドをブロックしない。"""
        return PendingPlan(
            waypoints=waypoints, index=index, segment_end=segment_end_index(waypoints, index),
            deadline_s=self._now_s() + parameters["plan_timeout_s"],
            timeout_s=parameters["plan_timeout_s"])

    def _poll_plan(self, pending: "PendingPlan", parameters):
        """戻り値: ("waiting"|"failed"|"done", 理由, 経路, 経路 index 列)。"""
        if pending.future is None:
            if not self._is_pose_fresh(parameters):
                # 姿勢途絶中は計画を保留する（abort しない）。復帰後に改めて期限を数える
                pending.deadline_s = self._now_s() + pending.timeout_s
                return "waiting", "", None, None
            if self._now_s() > pending.deadline_s:
                return "failed", "姿勢またはPlanPathサービスが得られずタイムアウト", None, None
            if not (self._is_pose_fresh(parameters) and self._plan_client.service_is_ready()):
                return "waiting", "", None, None
            request = PlanPath.Request()
            request.frame_id = GLOBAL_FRAME_ID
            request.start = self._latest_pose
            request.waypoints = list(pending.waypoints[pending.index:pending.segment_end + 1])
            pending.future = self._plan_client.call_async(request)
        if not pending.future.done():
            if self._now_s() > pending.deadline_s:
                pending.future.cancel()
                return "failed", "PlanPath がタイムアウト", None, None
            return "waiting", "", None, None
        response = pending.future.result()
        if response is None or not response.success:
            reason = response.message if response is not None else "応答なし"
            return "failed", f"PlanPath 失敗: {reason}", None, None
        problem = validate_plan_response(
            len(response.path.poses), response.waypoint_indices,
            pending.segment_end + 1 - pending.index)
        if problem:
            return "failed", f"PlanPath 応答が不正: {problem}", None, None
        return "done", "", response.path, list(response.waypoint_indices)

    def _build_turn_path(self, heading_rad: float) -> Path:
        """heading_rad の向きでその場に立つ 1 点の経路。controller は位置を見ず、最後の姿勢の向きへ回る。"""
        pose = PoseStamped()
        pose.header.frame_id = GLOBAL_FRAME_ID
        if self._latest_pose is not None:
            pose.pose.position.x = self._latest_pose.pose.position.x
            pose.pose.position.y = self._latest_pose.pose.position.y
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = quaternion_from_yaw(heading_rad)
        path = Path()
        path.poses.append(pose)
        return path

    def _publish_turn(self, generation, heading_rad: float) -> bool:
        """向き合わせの指示を出す。controller が合ったら AT_PATH_END を返す（合否の判定は controller の 1 か所）。"""
        return self._publish_if_current(
            generation, self._build_turn_path(heading_rad), is_turn_in_place=True)

    def _is_turn_complete(self) -> bool:
        """今の向き合わせの経路について、controller が AT_PATH_END を返したか（FollowStatus は path_id で絞ってある）。"""
        status = self._latest_follow_status
        return status is not None and status.state == FollowStatus.AT_PATH_END

    def _start_arrival(self, generation, target, waypoint_index, is_final) -> ArrivalProgress:
        """点に着いたので止める。向き合わせがあれば、その場で回る指示を出して ALIGNING に入る。"""
        heading_rad = float(target.heading_rad) if target.align_heading else None
        progress = ArrivalProgress(
            waypoint_index=waypoint_index,
            action=effective_arrival_action(target.arrival_action, is_final),
            wait_s=float(target.wait_s),
            heading_rad=heading_rad,
            phase_started_s=self._now_s(),
            is_turning=heading_rad is not None,
        )
        if heading_rad is None:
            self._publish_if_current(generation)  # 停止
            return progress
        if self._publish_turn(generation, heading_rad):
            self._transition_if_current(generation, MissionEvent.ALIGN_STARTED)
        return progress

    def _enter_manual(self, generation, is_final: bool) -> None:
        """手動区間に入る。停止経路は着いたとき（向き合わせなら回り終えたとき）に出してあり、ここでは経路を出さない。

        入る前に立っていた抜ける要求は捨てる（前の手動区間の要求で、着いた瞬間に勝手に自動へ戻らないように）。
        """
        with self._generation_lock:
            if not self._is_current(generation):
                return
            self._is_manual_resume_requested = False
            self._is_manual_at_final_waypoint = is_final
            self._state = next_state(self._state, MissionEvent.MANUAL_STARTED)
        self.get_logger().info(
            "手動区間に入った。パッドで動かし、X（resume_manual）で次の点から自動に戻る"
            if not is_final else "最後の点の手動区間に入った。X（resume_manual）で完了する")

    def _leave_manual_if_requested(self, generation, is_final: bool) -> bool:
        """抜ける要求があれば、要求を下ろして MANUAL から遷移する（最後の点なら完了、それ以外は次の点の計画へ）。

        要求の確認・下ろす・遷移を 1 回の lock の中で行う。分けると、要求を読んだあとに届いた pause が
        要求を取り消して success を返したのに、ループは抜けて走り出す。
        """
        with self._generation_lock:
            if not (self._is_current(generation) and self._is_manual_resume_requested):
                return False
            self._is_manual_resume_requested = False
            self._state = next_state(
                self._state, MissionEvent.FINAL_REACHED if is_final else MissionEvent.MANUAL_RESUMED)
            return True

    def _pause_at_arrival(self, generation) -> None:
        """PAUSE の行動。既存の pause と同じ PAUSED に入り、resume で次の点へ進む。"""
        self._is_pause_requested = True
        if self._publish_if_current(generation):
            self._transition_if_current(generation, MissionEvent.PAUSE)

    def _report_turn_state(self, progress: ArrivalProgress) -> ArrivalProgress:
        """向き合わせは時間切れにしない（向きが合うまで回り続ける。ユーザー決定）。

        controller の状態が変わったときだけ理由をログに出す（BLOCKED = 障害物で止まっている、など）。
        状態は feedback の ALIGNING のまま、follow_state にも出る。
        """
        status = self._latest_follow_status
        if status is None or status.state == progress.reported_follow_state:
            return progress
        message = (
            f"点 {progress.waypoint_index} の向き合わせ中、controller の状態が {status.state} になった"
            "（BLOCKED=4 は障害物で止まっている。向きが合うまで待ち続ける）")
        if status.state == FollowStatus.OK:  # rclpy は 1 か所の呼び出しで重大度を変えられないので、別々に呼ぶ
            self.get_logger().info(message)
        else:
            self.get_logger().warn(message)
        return replace(progress, reported_follow_state=status.state)

    def _tick_arrival(self, generation, progress: ArrivalProgress):
        """到着した点の行動を 1 tick 進める。戻り値: (新しい進み具合, ArrivalOutcome)。"""
        now_s = self._now_s()
        if progress.is_turning:
            if self._is_turn_complete():
                self._publish_if_current(generation)  # 向き合わせの指示を止める（停止）
                progress = replace(progress, is_turning=False, phase_started_s=now_s)
            else:
                return self._report_turn_state(progress), ArrivalOutcome.RUNNING
        if progress.action == ARRIVAL_PAUSE:
            self._pause_at_arrival(generation)
            return progress, ArrivalOutcome.PAUSED
        if progress.action == ARRIVAL_MANUAL:
            return progress, ArrivalOutcome.MANUAL
        if progress.action == ARRIVAL_WAIT and progress.wait_s > 0.0:
            if self._state is not MissionState.WAITING:
                self._transition_if_current(generation, MissionEvent.WAIT_STARTED)
                progress = replace(progress, phase_started_s=now_s)
            if has_elapsed(progress.phase_started_s, now_s, progress.wait_s):
                return progress, ArrivalOutcome.COMPLETED
            return progress, ArrivalOutcome.RUNNING
        return progress, ArrivalOutcome.COMPLETED

    def _distance_to_next_waypoint_m(self, waypoints, index, parameters) -> float:
        """手動区間の feedback: 抜けたら向かう点までの距離。最後の点の手動区間（次が無い）は 0。"""
        if index >= len(waypoints):
            return 0.0
        return self._distance_to_waypoint_m(waypoints[index], parameters)

    def _distance_to_waypoint_m(self, target, parameters) -> float:
        if not self._is_pose_fresh(parameters):
            return 0.0
        position = self._latest_pose.pose.position
        return math.hypot(position.x - target.x, position.y - target.y)

    def _execute(self, goal_handle):
        generation = self._bump_generation()
        try:
            return self._run_goal(goal_handle, generation)
        except Exception as error:  # noqa: BLE001 例外でも必ず停止経路を出して abort する
            self.get_logger().error(f"mission 実行中の例外: {error!r}")
            return self._finish(goal_handle, generation, False, f"内部エラー: {error!r}", 0)

    def _run_goal(self, goal_handle, generation):
        waypoints = list(goal_handle.request.waypoints)
        index = goal_handle.request.start_index
        parameters = self._mission_parameters
        with self._generation_lock:
            is_superseded = not self._is_current(generation)
            if not is_superseded:
                if self._state is not MissionState.IDLE:
                    self._publish_path_locked()  # preempt: 古い経路で走らせたまま計画を待たない
                self._is_pause_requested = False
                self._is_manual_resume_requested = False
                self._is_large_correction_pending = False
                self._state = next_state(self._state, MissionEvent.GOAL_ACCEPTED)
        if is_superseded:
            return self._finish(goal_handle, generation, False, "開始前に打ち切られた", index)
        pending = self._begin_plan(waypoints, index, parameters)
        path_indices, plan_offset, segment_end = None, index, index
        arrival: ArrivalProgress | None = None
        suspended_arrival: ArrivalProgress | None = None  # pause で止めた向き合わせ・待機の続き（resume で続ける）
        tracker = NoMotionTracker()
        plan_sent_s, has_resent = self._now_s(), False
        period_s = 1.0 / parameters["tick_hz"]
        while rclpy.ok():
            time.sleep(period_s)
            parameters = self._mission_parameters
            if not self._is_current(generation):
                return self._finish(
                    goal_handle, generation, False, "preempt または deactivate で打ち切られた", index)
            if goal_handle.is_cancel_requested:
                return self._finish(goal_handle, generation, False, "キャンセルされた", index)

            if self._state is MissionState.MANUAL:
                # 経路を出さず、FollowStatus の監視も到達判定もしない（手で次の点の近くを通っても進めない）
                self._is_pause_requested = False  # 行き違いで立った pause は捨てる（止まっていて、自動では動かない）
                is_final = index >= len(waypoints)
                if not self._leave_manual_if_requested(generation, is_final):
                    goal_handle.publish_feedback(self._build_feedback(
                        index, self._distance_to_next_waypoint_m(waypoints, index, parameters), False))
                    continue
                self._is_large_correction_pending = False
                if is_final:  # 最後の点の手動区間: 計画し直さず完了
                    return self._finish(goal_handle, generation, True, "全点到達", index)
                self.get_logger().info(f"手動区間を抜けた。今の位置から点 {index} へ計画する")
                pending = self._begin_plan(waypoints, index, parameters)
            elif self._state is MissionState.PAUSED:
                if not self._is_pause_requested:
                    self._is_large_correction_pending = False
                    if suspended_arrival is not None:  # 向き合わせ・待機中の pause からの resume: 続きをやる（飛ばさない）
                        arrival = replace(suspended_arrival, phase_started_s=self._now_s())
                        suspended_arrival = None
                        if arrival.is_turning:
                            self._publish_turn(generation, arrival.heading_rad)
                            self._transition_if_current(generation, MissionEvent.ALIGN_RESUMED)
                        elif arrival.action == ARRIVAL_MANUAL:
                            self._enter_manual(generation, index >= len(waypoints))
                            arrival = None
                            continue
                        else:
                            self._transition_if_current(generation, MissionEvent.WAIT_RESUMED)
                    else:
                        self._transition_if_current(generation, MissionEvent.RESUME)
                        if index >= len(waypoints):  # 最後の点の PAUSE からの resume: 計画し直さず完了
                            return self._finish(goal_handle, generation, True, "全点到達", index)
                        pending = self._begin_plan(waypoints, index, parameters)
                if self._state is MissionState.PAUSED:
                    goal_handle.publish_feedback(self._build_feedback(index, 0.0, False))
                    continue
            elif self._is_pause_requested:
                pending = None  # 計画待ちも破棄して停止する
                if arrival is not None:  # 向き合わせ・待機は止めて続きを取っておく（resume で続ける）
                    suspended_arrival = arrival.suspended(self._now_s())
                    arrival = None
                if self._publish_if_current(generation):
                    self._transition_if_current(generation, MissionEvent.PAUSE)
                continue
            if arrival is not None:
                arrival, outcome = self._tick_arrival(generation, arrival)
                if outcome is ArrivalOutcome.PAUSED:
                    arrival = None
                    continue
                if outcome is ArrivalOutcome.MANUAL:
                    self._enter_manual(generation, index >= len(waypoints))
                    arrival = None
                    continue
                if outcome is ArrivalOutcome.RUNNING:
                    goal_handle.publish_feedback(self._build_feedback(
                        arrival.waypoint_index,
                        self._distance_to_waypoint_m(waypoints[arrival.waypoint_index], parameters),
                        False))
                    continue
                arrival = None  # COMPLETED
                if index >= len(waypoints):
                    self._transition_if_current(generation, MissionEvent.FINAL_REACHED)
                    return self._finish(goal_handle, generation, True, "全点到達", index)
                self._transition_if_current(generation, MissionEvent.ARRIVAL_COMPLETED)
                self._is_large_correction_pending = False
                pending = self._begin_plan(waypoints, index, parameters)
            if (
                pending is None
                and should_replan_on_large_correction(
                    self._state, self._is_large_correction_pending,
                    parameters["replan_on_large_correction"])
            ):
                pending = self._begin_plan(waypoints, index, parameters)
                self._is_large_correction_pending = False

            if pending is not None:
                outcome, reason, path, indices = self._poll_plan(pending, parameters)
                if outcome == "failed":
                    self._transition_if_current(generation, MissionEvent.PLAN_FAILED)
                    return self._finish(goal_handle, generation, False, reason, index)
                if outcome == "waiting":
                    goal_handle.publish_feedback(
                        self._build_feedback(index, 0.0, False, is_planning=True))
                    continue
                self._is_large_correction_pending = False  # 新しい経路は現在位置から計画済み
                if not self._publish_if_current(generation, path, indices):
                    continue  # 次の tick で打ち切りを検出する
                self._transition_if_current(generation, MissionEvent.PLAN_SUCCEEDED)
                path_indices, plan_offset, segment_end = indices, pending.index, pending.segment_end
                plan_sent_s, has_resent = self._now_s(), False
                pending = None
            if path_indices is None:
                continue

            status = self._latest_follow_status
            if status is not None and self._follow_status_time_s > plan_sent_s:
                has_resent = False
            last_alive_s = max(plan_sent_s, self._follow_status_time_s) if status else plan_sent_s
            if self._now_s() - last_alive_s > parameters["plan_timeout_s"]:
                if has_resent:
                    return self._finish(
                        goal_handle, generation, False, "FollowStatus が途絶または不一致", index)
                with self._generation_lock:
                    if self._is_current(generation) and self._last_path_message is not None:
                        self._path_publisher.publish(self._last_path_message)
                plan_sent_s, has_resent = self._now_s(), True

            if not self._is_pose_fresh(parameters):
                goal_handle.publish_feedback(self._build_feedback(index, 0.0, False))
                continue  # 到達判定は保留（abort しない）
            pose = self._latest_pose
            target = waypoints[index]
            distance_m = math.hypot(
                pose.pose.position.x - target.x, pose.pose.position.y - target.y)
            # 区間の最後の点は経路の終わりなので、最後の点と同じ扱い（最後の到達半径、距離条件だけ）にする
            radius_m = effective_arrival_radius_m(
                target.arrival_radius_m, index == segment_end,
                parameters["default_arrival_radius_m"], parameters["final_arrival_radius_m"])
            new_index = advance_waypoint_index(
                index, segment_end + 1, distance_m, radius_m,
                status.closest_index if status is not None else None,
                path_indices[index - plan_offset], parameters["pass_index_margin"])
            if new_index > index:
                arrived = waypoints[index]
                is_final = new_index == len(waypoints)
                if not is_stopping_arrival(arrived.arrival_action, arrived.align_heading, is_final):
                    index = new_index  # 中間点の PASS: 止まらず、減速もしないで次の区間へ
                elif is_final and not arrived.align_heading and effective_arrival_action(
                        arrived.arrival_action, is_final) not in (ARRIVAL_WAIT, ARRIVAL_PAUSE, ARRIVAL_MANUAL):
                    # 最後の点の STOP（PASS の読み替えを含む）: 経路の終わりで止まって完了
                    self._transition_if_current(generation, MissionEvent.FINAL_REACHED)
                    return self._finish(goal_handle, generation, True, "全点到達", new_index)
                else:
                    arrival = self._start_arrival(generation, arrived, index, is_final)
                    index = new_index
                    goal_handle.publish_feedback(self._build_feedback(arrival.waypoint_index, distance_m, False))
                    continue

            tracker, is_not_moving = update_no_motion(
                tracker, self._now_s(), pose.pose.position.x, pose.pose.position.y,
                status.commanded_linear_mps if status is not None else 0.0,
                parameters["v_progress_min"], parameters["no_motion_timeout_s"],
                parameters["no_motion_distance_m"])
            if is_not_moving:
                self.get_logger().warn("指令しているのに動いていない（モーター無効・空転の可能性）")
            goal_handle.publish_feedback(self._build_feedback(index, distance_m, is_not_moving))
        return self._finish(goal_handle, generation, False, "シャットダウン", index)


@dataclass
class PendingPlan:
    """応答待ちの PlanPath 要求。deadline はサービス待ちと応答待ちで共有する。"""

    waypoints: list
    index: int
    segment_end: int  # 計画する区間の最後の点（最初の止まる点。無ければ最後の点）
    deadline_s: float
    timeout_s: float
    future: object = None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
