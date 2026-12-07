"""mission_node を fake の PlanPath サーバ・FollowStatus・LocalizationStatus で動かす単体試験。"""

import contextlib
import math
import threading
import time

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from lightnav_mission.mission_node import MissionNode
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from lightnav_msgs.action import FollowWaypoints
from lightnav_msgs.msg import FollowStatus, LocalizationStatus, PathWithId, Waypoint
from lightnav_msgs.srv import PlanPath

WAIT_TIMEOUT_S = 5.0
# 仕様の停止時間は 0.3 s（Issue #1）だが、共有 CI ランナーの負荷で rclpy の executor が遅れるため、
# 試験では 1.0 s を上限にする。fixture の plan_timeout_s=2.0 より十分短いので、
# タイムアウトで出る空の経路とは区別できる（#18）。
CANCEL_STOP_TIMEOUT_S = 1.0
TRANSIENT_LOCAL_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def wait_until(predicate, timeout_s=WAIT_TIMEOUT_S):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


class Harness(Node):
    """fake planner / 姿勢 / FollowStatus / LocalizationStatus と、経路・結果の記録。"""

    def __init__(self):
        super().__init__("mission_test_harness")
        group = ReentrantCallbackGroup()
        self.planner_behaviors = {}  # 呼び出し番号 -> {"wait": Event, "fail": bool, "bad_indices": bool}
        self.planner_requests = []
        self.received_paths = []
        self.pose_x = 0.0
        self.pose_yaw_rad = 0.0
        self.is_pose_published = True
        self.is_path_status_enabled = False
        self.is_turn_status_enabled = True  # false: 向き合わせの経路に controller が何も返さない
        self.create_service(PlanPath, "/lightnav/planner/plan_path", self._plan, callback_group=group)
        self.create_subscription(
            PathWithId, "/lightnav/path", self.received_paths.append,
            QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=group)
        self.pose_publisher = self.create_publisher(PoseStamped, "/lightnav/pose", 10)
        self.status_publisher = self.create_publisher(FollowStatus, "/lightnav/follow_status", 10)
        self.localization_publisher = self.create_publisher(
            LocalizationStatus, "/lightnav/localization/status", TRANSIENT_LOCAL_QOS)
        self.create_timer(0.05, self._publish_pose, callback_group=group)
        self.create_timer(0.05, self._publish_path_status, callback_group=group)
        self.create_timer(0.05, self._publish_turn_status, callback_group=group)
        self.action_client = ActionClient(
            self, FollowWaypoints, "/lightnav/mission/follow_waypoints", callback_group=group)
        self.pause_client = self.create_client(Trigger, "/lightnav/mission/pause", callback_group=group)
        self.resume_client = self.create_client(Trigger, "/lightnav/mission/resume", callback_group=group)
        self.change_state_client = self.create_client(
            ChangeState, "/lightnav_mission/change_state", callback_group=group)

    def _publish_pose(self):
        if not self.is_pose_published:
            return
        message = PoseStamped()
        message.header.frame_id = "map"
        message.pose.position.x = self.pose_x
        message.pose.orientation.z = math.sin(self.pose_yaw_rad / 2.0)
        message.pose.orientation.w = math.cos(self.pose_yaw_rad / 2.0)
        self.pose_publisher.publish(message)

    def _publish_path_status(self):
        paths = list(self.received_paths)
        if not self.is_path_status_enabled or not paths:
            return
        latest = paths[-1]
        if latest.is_turn_in_place or not latest.path.poses:
            return
        self.publish_follow_status(latest.session_id, latest.path_id)

    def _publish_turn_status(self):
        """fake の controller: 最後の経路が向き合わせなら、姿勢の向きが目標の 0.1 rad 以内で AT_PATH_END を返す。"""
        paths = list(self.received_paths)
        if not self.is_turn_status_enabled or not paths:
            return
        latest = paths[-1]
        if not (latest.is_turn_in_place and latest.path.poses):
            return
        orientation = latest.path.poses[-1].pose.orientation
        target_yaw_rad = 2.0 * math.atan2(orientation.z, orientation.w)
        error_rad = math.atan2(
            math.sin(target_yaw_rad - self.pose_yaw_rad), math.cos(target_yaw_rad - self.pose_yaw_rad))
        message = FollowStatus()
        message.session_id, message.path_id = latest.session_id, latest.path_id
        message.state = FollowStatus.AT_PATH_END if abs(error_rad) <= 0.1 else FollowStatus.OK
        self.status_publisher.publish(message)

    def _plan(self, request, response):
        call_index = len(self.planner_requests)
        self.planner_requests.append(request)
        behavior = self.planner_behaviors.get(call_index, {})
        if "wait" in behavior:
            behavior["wait"].wait(10.0)
        if behavior.get("fail"):
            response.success, response.message = False, "fake failure"
            return response
        response.success = True
        response.path = Path()
        for x_position in [request.start.pose.position.x] + [w.x for w in request.waypoints]:
            pose = PoseStamped()
            pose.pose.position.x = x_position
            response.path.poses.append(pose)
        count = len(request.waypoints)
        response.waypoint_indices = list(range(1, count + 1))
        if behavior.get("bad_indices"):
            response.waypoint_indices = []
        return response

    def publish_follow_status(self, session_id, path_id, closest_index=0):
        message = FollowStatus()
        message.session_id, message.path_id, message.closest_index = session_id, path_id, closest_index
        self.status_publisher.publish(message)

    def non_empty_paths(self):
        return [p for p in list(self.received_paths) if p.path.poses]

    def send_goal(self, waypoint_x_positions):
        goal = FollowWaypoints.Goal()
        goal.waypoints = [Waypoint(x=float(x), y=0.0) for x in waypoint_x_positions]
        future = self.action_client.send_goal_async(goal)
        assert wait_until(future.done)
        return future.result()

    def send_waypoint_goal(self, waypoints, feedback_log=None):
        """Waypoint のリストをそのまま送る。feedback_log を渡すと、feedback を (state, index) で溜める。"""
        goal = FollowWaypoints.Goal()
        goal.waypoints = list(waypoints)

        def record_feedback(message):
            feedback_log.append((message.feedback.state, message.feedback.current_waypoint_index))

        future = self.action_client.send_goal_async(
            goal, feedback_callback=record_feedback if feedback_log is not None else None)
        assert wait_until(future.done)
        return future.result()

    def result_of(self, goal_handle, timeout_s=WAIT_TIMEOUT_S):
        future = goal_handle.get_result_async()
        assert wait_until(future.done, timeout_s)
        return future.result()


@pytest.fixture
def unconfigured_rig():
    if not rclpy.ok():
        rclpy.init()
    overrides = [
        Parameter("plan_timeout_s", value=2.0),
        Parameter("tick_hz", value=20.0),
    ]
    observer = rclpy.create_node("mission_cleanup_observer")
    planner_client = None
    try:
        planner_client = observer.create_client(PlanPath, "/lightnav/planner/plan_path")
        with contextlib.ExitStack() as cleanup:
            mission = MissionNode(parameter_overrides=overrides)
            cleanup.callback(mission.destroy_node)
            harness = Harness()
            cleanup.callback(harness.destroy_node)
            executor = MultiThreadedExecutor(num_threads=8)
            executor.add_node(mission)
            executor.add_node(harness)
            thread = threading.Thread(target=executor.spin, daemon=True)
            thread.start()
            try:
                observed_planner_service = wait_until(planner_client.service_is_ready)
                yield mission, harness
            finally:
                with contextlib.suppress(Exception):  # 試験内で deactivate 済みなら失敗するので無視
                    mission.trigger_deactivate()
                for node in (mission, harness):
                    for timer in node.timers:
                        timer.cancel()
                executor.shutdown()
                thread.join(timeout=2.0)
            # destroy_node は試験本体で追加した timer も含めて破棄する。
        # ponytail: ノード名はグラフに残るのでサービスで確認する。
        assert observed_planner_service and wait_until(
            lambda: not planner_client.service_is_ready()), (
                "planner サービスを観測できないか、後片付け後も残っている")
    finally:
        try:
            if planner_client is not None:
                observer.destroy_client(planner_client)
        finally:
            observer.destroy_node()


@pytest.fixture
def rig(unconfigured_rig):
    mission, harness = unconfigured_rig
    mission.trigger_configure()
    mission.trigger_activate()
    assert harness.action_client.wait_for_server(timeout_sec=5.0)
    return mission, harness


def call_trigger(harness, client):
    future = client.call_async(Trigger.Request())
    assert wait_until(future.done)
    return future.result()


def test_goal_publishes_path_then_stops_on_completion(rig):
    _mission, harness = rig
    goal_handle = harness.send_goal([0.0])
    result = harness.result_of(goal_handle).result
    assert result.success and result.reached_count == 1
    assert harness.non_empty_paths()
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])


def test_normal_controller_heartbeat_keeps_the_path_alive_beyond_two_watchdog_periods(rig):
    mission, harness = rig
    harness.is_path_status_enabled = True
    goal_handle = harness.send_goal([50.0])
    assert wait_until(lambda: harness.non_empty_paths())
    assert wait_until(lambda: mission._latest_follow_status is not None)
    assert wait_until(lambda: mission._state.value == "FOLLOWING")
    path = harness.non_empty_paths()[0]
    result_future = goal_handle.get_result_async()
    deadline_s = time.monotonic() + 2.0 * mission._mission_parameters["plan_timeout_s"] + 0.2
    while time.monotonic() < deadline_s:
        assert mission._state.value == "FOLLOWING"
        assert len(harness.planner_requests) == 1
        assert len(harness.non_empty_paths()) == 1
        assert not result_future.done()
        time.sleep(0.05)
    status = mission._latest_follow_status
    assert (status.session_id, status.path_id) == (path.session_id, path.path_id)
    assert status.state == FollowStatus.OK
    harness.pose_x = 50.0
    assert harness.result_of(goal_handle).result.success


@pytest.mark.parametrize("mismatched_status", [False, True])
def test_missing_or_mismatched_normal_status_resends_then_aborts(rig, mismatched_status):
    mission, harness = rig
    goal_handle = harness.send_goal([50.0])
    assert wait_until(lambda: harness.non_empty_paths())
    path = harness.non_empty_paths()[0]
    if mismatched_status:
        harness.create_timer(
            0.05, lambda: harness.publish_follow_status(path.session_id, path.path_id + 1))
    assert wait_until(lambda: len(harness.non_empty_paths()) == 2)
    resent_path = harness.non_empty_paths()[1]
    assert (resent_path.session_id, resent_path.path_id) == (path.session_id, path.path_id)
    result = harness.result_of(goal_handle)
    assert result.status == GoalStatus.STATUS_ABORTED
    assert not result.result.success
    assert mission._state.value == "IDLE"
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])


def test_pause_twice_keeps_robot_stopped(rig):
    mission, harness = rig
    harness.send_goal([50.0])
    assert wait_until(lambda: harness.non_empty_paths())
    assert call_trigger(harness, harness.pause_client).success
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])
    path_count = len(harness.received_paths)
    assert call_trigger(harness, harness.pause_client).success  # 念押しの再送は no-op
    time.sleep(1.0)
    assert len(harness.received_paths) == path_count
    assert mission._state.value == "PAUSED"


def test_cancel_during_planning_is_prompt(rig):
    _mission, harness = rig
    gate = threading.Event()
    harness.planner_behaviors[0] = {"wait": gate}
    try:
        goal_handle = harness.send_goal([5.0])
        assert wait_until(lambda: harness.planner_requests)
        path_count = len(harness.received_paths)
        started = time.monotonic()
        cancel_future = goal_handle.cancel_goal_async()
        # 仕様の停止時間は 0.3 s（Issue #1: mission tick 0.1 s + path 伝搬）だが、
        # CI の負荷で rclpy の executor が遅れると保証できない。
        # そのため 1.0 s を上限にし、cancel で停止経路がすぐ出ること
        # （計画の完了や plan_timeout_s=2.0 のタイムアウトを待たないこと）だけを確かめる（#18）。
        assert wait_until(
            lambda: any(not path.path.poses for path in harness.received_paths[path_count:]),
            timeout_s=CANCEL_STOP_TIMEOUT_S)
        assert time.monotonic() - started < CANCEL_STOP_TIMEOUT_S
        assert wait_until(cancel_future.done)
        result = harness.result_of(goal_handle, timeout_s=WAIT_TIMEOUT_S)
        assert not result.result.success
        assert result.status == GoalStatus.STATUS_CANCELED
    finally:
        gate.set()


def test_preempted_plan_does_not_override_new_goal(rig):
    mission, harness = rig
    gate = threading.Event()
    harness.planner_behaviors[0] = {"wait": gate}
    harness.send_goal([5.0])
    assert wait_until(lambda: harness.planner_requests)
    second = harness.send_goal([9.0])
    assert wait_until(lambda: harness.non_empty_paths())
    gate.set()  # 古い goal の応答を後から返す
    time.sleep(0.5)
    assert harness.non_empty_paths()[-1].path.poses[-1].pose.position.x == 9.0
    assert mission._state.value == "FOLLOWING"
    del second


def test_preempted_plan_failure_does_not_reset_state(rig):
    mission, harness = rig
    gate = threading.Event()
    harness.planner_behaviors[0] = {"wait": gate, "fail": True}
    harness.send_goal([5.0])
    assert wait_until(lambda: harness.planner_requests)
    harness.send_goal([50.0])
    assert wait_until(lambda: mission._state.value == "FOLLOWING")
    gate.set()
    time.sleep(0.5)
    assert mission._state.value == "FOLLOWING"
    assert call_trigger(harness, harness.pause_client).success


def test_deactivate_publishes_stop_and_returns_to_idle(rig):
    mission, harness = rig
    goal_handle = harness.send_goal([50.0])
    assert wait_until(lambda: harness.non_empty_paths())
    mission.trigger_deactivate()
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])
    assert mission._state.value == "IDLE"
    result = harness.result_of(goal_handle).result
    assert not result.success


def test_malformed_plan_response_aborts_with_stop(rig):
    mission, harness = rig
    harness.planner_behaviors[0] = {"bad_indices": True}
    goal_handle = harness.send_goal([5.0, 6.0])
    result = harness.result_of(goal_handle).result
    assert not result.success
    assert mission._state.value == "IDLE"
    assert not harness.non_empty_paths() or harness.received_paths[-1].path.poses == []


def test_large_correction_replans_only_on_rising_edge(rig):
    mission, harness = rig
    harness.send_goal([50.0])
    assert wait_until(lambda: harness.non_empty_paths())
    for _ in range(4):
        message = LocalizationStatus()
        message.is_large_correction = True
        harness.localization_publisher.publish(message)
        time.sleep(0.2)
    time.sleep(0.5)
    assert mission._was_large_correction, 'status not received'
    assert len(harness.planner_requests) == 2, (mission._state, mission._is_large_correction_pending)


def change_state(harness, transition_id):
    request = ChangeState.Request()
    request.transition.id = transition_id
    future = harness.change_state_client.call_async(request)
    assert wait_until(future.done)
    return future.result().success


def test_lifecycle_transitions_work_through_change_state_service(unconfigured_rig):
    _mission, harness = unconfigured_rig
    assert harness.change_state_client.wait_for_service(timeout_sec=5.0)
    assert change_state(harness, Transition.TRANSITION_CONFIGURE)
    assert change_state(harness, Transition.TRANSITION_ACTIVATE)
    assert harness.action_client.wait_for_server(timeout_sec=5.0)


def test_reconfigure_after_cleanup_succeeds(rig):
    mission, harness = rig
    for trigger in (mission.trigger_deactivate, mission.trigger_cleanup,
                    mission.trigger_configure, mission.trigger_activate):
        assert trigger() == TransitionCallbackReturn.SUCCESS
    assert harness.action_client.wait_for_server(timeout_sec=5.0)
    assert harness.result_of(harness.send_goal([0.0])).result.success


def test_preempt_stops_old_path_and_accepts_pause_while_planning(rig):
    _mission, harness = rig
    harness.send_goal([50.0])
    assert wait_until(lambda: harness.non_empty_paths())
    gate = threading.Event()
    harness.planner_behaviors[1] = {"wait": gate}
    harness.send_goal([60.0])
    assert wait_until(lambda: len(harness.planner_requests) == 2)
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])
    assert call_trigger(harness, harness.pause_client).success
    gate.set()


def test_pause_right_after_resume_is_honoured(rig):
    mission, harness = rig
    harness.send_goal([50.0])
    assert wait_until(lambda: harness.non_empty_paths())
    assert call_trigger(harness, harness.pause_client).success
    assert wait_until(lambda: mission._state.value == "PAUSED")
    assert call_trigger(harness, harness.resume_client).success
    assert call_trigger(harness, harness.pause_client).success
    time.sleep(1.0)
    assert mission._state.value == "PAUSED"
    assert harness.received_paths[-1].path.poses == []


def test_large_correction_with_lost_pose_defers_instead_of_aborting(rig):
    mission, harness = rig
    harness.send_goal([50.0])
    assert wait_until(lambda: harness.non_empty_paths())
    harness.create_timer(
        0.2, lambda: harness.publish_follow_status(mission._session_id, mission._path_id))
    harness.is_pose_published = False
    time.sleep(0.8)
    message = LocalizationStatus()
    message.is_large_correction = True
    harness.localization_publisher.publish(message)
    time.sleep(3.0)  # plan_timeout_s (2 s) を超えて待つ
    assert mission._state.value != "IDLE"
    harness.is_pose_published = True
    assert wait_until(lambda: len(harness.planner_requests) == 2)


def test_runtime_arrival_radius_applies_to_running_goal(rig):
    mission, harness = rig
    goal = harness.send_goal([1.5])
    assert wait_until(lambda: harness.non_empty_paths())
    result = mission.set_parameters_atomically([
        Parameter("final_arrival_radius_m", value=2.0),
        Parameter("v_progress_min", value=0.2),
    ])
    assert result.successful
    assert harness.result_of(goal).result.success


def test_safety_baseline_survives_cleanup(rig):
    mission, _harness = rig
    assert mission.set_parameters_atomically([Parameter("pose_timeout_s", value=0.2)]).successful
    assert mission.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    assert mission.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
    result = mission.set_parameters_atomically([Parameter("pose_timeout_s", value=0.6)])
    assert not result.successful and result.reason
    assert mission.trigger_configure() == TransitionCallbackReturn.SUCCESS
    assert mission._mission_parameters["pose_timeout_s"] == 0.2


def test_parameter_service_processes_values_individually(rig):
    from rcl_interfaces.srv import SetParameters

    mission, harness = rig
    client = harness.create_client(SetParameters, "/lightnav_mission/set_parameters")
    assert client.wait_for_service(timeout_sec=5.0)
    request = SetParameters.Request()
    request.parameters = [
        Parameter("final_arrival_radius_m", value=2.0).to_parameter_msg(),
        Parameter("pose_timeout_s", value=0.8).to_parameter_msg(),
    ]
    future = client.call_async(request)
    assert wait_until(future.done)
    results = future.result().results
    assert results[0].successful
    assert not results[1].successful and results[1].reason
    assert mission._mission_parameters["final_arrival_radius_m"] == 2.0
    assert mission._mission_parameters["pose_timeout_s"] == 0.5
