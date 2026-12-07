"""到着時の行動（PASS / STOP / WAIT / PAUSE）の mission_node 試験（Issue #108 PR 1）。

向き合わせ（align_heading）は、その場で回る指示（`PathWithId.is_turn_in_place`、1 点の経路で最後の姿勢が向き）を
出し、controller が合ったと返す（その path_id の FollowStatus が AT_PATH_END）まで ALIGNING で待つ。

fake の PlanPath サーバと姿勢で動かす。姿勢（pose_x, pose_yaw_rad）を試験が動かして「到着」を作る。
fake の planner は waypoint ごとに index 1..n の経路を返し、停止指示は poses が空の経路。
fake の controller（Harness._publish_turn_status）は、向き合わせの指示に対し、姿勢の向きが目標の 0.1 rad 以内で
AT_PATH_END を返す。向き合わせの指示は is_turn_in_place が true の経路で見分ける。
"""

import math
import time

import pytest
from action_msgs.msg import GoalStatus
from lightnav_mission.mission_node import ArrivalOutcome
from test_mission_node import call_trigger, wait_until

from lightnav_msgs.msg import FollowStatus, Waypoint

WAYPOINT_X = 10.0
FINAL_X = 20.0
HEADING_RAD = 1.0


@pytest.fixture(autouse=True)
def normal_controller_heartbeat(rig):
    _mission, harness = rig
    harness.is_path_status_enabled = True


@pytest.fixture
def controlled_mission_clock(rig, monkeypatch):
    mission, _harness = rig
    current_time_s = mission._now_s()
    processed_arrival_ticks = []
    original_tick_arrival = mission._tick_arrival

    monkeypatch.setattr(mission, "_now_s", lambda: current_time_s)

    def record_arrival_tick(generation, progress):
        tick_time_s = current_time_s
        updated_progress, outcome = original_tick_arrival(generation, progress)
        processed_arrival_ticks.append((tick_time_s, outcome))
        return updated_progress, outcome

    monkeypatch.setattr(mission, "_tick_arrival", record_arrival_tick)

    def advance_time(duration_s):
        nonlocal current_time_s
        target_time_s = current_time_s + duration_s
        while current_time_s < target_time_s:
            # Let the real pose publisher keep up without crossing the 0.5 s freshness limit.
            current_time_s = min(current_time_s + 0.1, target_time_s)
            assert wait_until(lambda step_time_s=current_time_s: mission._latest_pose_time_s == step_time_s)

    def arrival_is_running_at_current_time():
        return bool(processed_arrival_ticks) and processed_arrival_ticks[-1] == (
            current_time_s, ArrivalOutcome.RUNNING)

    assert wait_until(lambda: mission._latest_pose_time_s == current_time_s)
    return advance_time, arrival_is_running_at_current_time


def waypoint(x, **fields):
    return Waypoint(x=float(x), y=0.0, **fields)


def two_waypoints(first_waypoint_fields):
    return [waypoint(WAYPOINT_X, **first_waypoint_fields), waypoint(FINAL_X)]


def planned_requests_after(harness, count):
    return len(harness.planner_requests) >= count


def stop_paths(harness):
    return [path for path in list(harness.received_paths) if not path.path.poses]


def arrive_at(harness, x):
    harness.pose_x = float(x)


def start_and_arrive(harness, waypoints, feedback_log=None):
    goal_handle = harness.send_waypoint_goal(waypoints, feedback_log)
    assert wait_until(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    return goal_handle


def test_default_fields_keep_the_current_behavior(rig):
    """新しい欄を書かない goal は、中間点で止まらず再計画もせず、最後の点で止まって成功する。"""
    mission, harness = rig
    goal_handle = harness.send_waypoint_goal([waypoint(WAYPOINT_X), waypoint(FINAL_X)])
    assert wait_until(lambda: harness.non_empty_paths())
    stops_before = len(stop_paths(harness))
    arrive_at(harness, WAYPOINT_X)
    assert wait_until(lambda: mission._state.value == "FOLLOWING")
    time.sleep(0.5)
    assert len(harness.planner_requests) == 1
    assert len(stop_paths(harness)) == stops_before
    arrive_at(harness, FINAL_X)
    result = harness.result_of(goal_handle).result
    assert result.success and result.reached_count == 2
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])


def test_pass_at_the_final_waypoint_is_read_as_stop(rig):
    _mission, harness = rig
    goal_handle = harness.send_waypoint_goal([waypoint(FINAL_X, arrival_action=Waypoint.ARRIVAL_PASS)])
    assert wait_until(lambda: harness.non_empty_paths())
    arrive_at(harness, FINAL_X)
    result = harness.result_of(goal_handle).result
    assert result.success and result.reached_count == 1
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])


def test_stop_at_an_intermediate_waypoint_stops_then_plans_the_rest(rig):
    mission, harness = rig
    goal_handle = start_and_arrive(harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_STOP}))
    assert wait_until(lambda: planned_requests_after(harness, 2))
    assert [w.x for w in harness.planner_requests[1].waypoints] == [FINAL_X]
    assert harness.planner_requests[1].start.pose.position.x == WAYPOINT_X
    assert len(stop_paths(harness)) >= 1
    assert wait_until(lambda: mission._state.value == "FOLLOWING")
    arrive_at(harness, FINAL_X)
    assert harness.result_of(goal_handle).result.reached_count == 2


def test_wait_holds_the_stop_for_wait_s_then_continues(rig, controlled_mission_clock):
    mission, harness = rig
    advance_time, arrival_is_running_at_current_time = controlled_mission_clock
    feedback_log = []
    goal_handle = start_and_arrive(
        harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 1.0}), feedback_log)
    assert wait_until(lambda: mission._state.value == "WAITING")
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])
    advance_time(0.5)
    assert wait_until(arrival_is_running_at_current_time)
    assert mission._state.value == "WAITING"
    assert len(harness.planner_requests) == 1  # 待っている間は次の区間を計画しない
    advance_time(0.4)
    assert wait_until(arrival_is_running_at_current_time)
    assert mission._state.value == "WAITING" and len(harness.planner_requests) == 1
    advance_time(0.11)
    assert wait_until(lambda: planned_requests_after(harness, 2))
    assert wait_until(lambda: mission._state.value == "FOLLOWING")
    assert ("WAITING", 0) in feedback_log  # 待機中の点の番号を出す
    arrive_at(harness, FINAL_X)
    assert harness.result_of(goal_handle).result.success


def test_a_wait_longer_than_the_plan_timeout_does_not_trip_the_watchdog(rig, controlled_mission_clock):
    """FollowStatus が来なくても（停止経路を出しているので当然）、待機中は途絶として abort しない。"""
    mission, harness = rig
    advance_time, arrival_is_running_at_current_time = controlled_mission_clock
    harness.is_path_status_enabled = False
    start_and_arrive(harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 3.0}))
    assert wait_until(lambda: mission._state.value == "WAITING")
    advance_time(2.6)  # fixture の plan_timeout_s（2.0 s）より長い
    assert wait_until(arrival_is_running_at_current_time)
    assert mission._state.value == "WAITING"


def test_wait_of_zero_seconds_behaves_like_stop(rig):
    mission, harness = rig
    start_and_arrive(harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 0.0}))
    assert wait_until(lambda: planned_requests_after(harness, 2))
    assert wait_until(lambda: mission._state.value == "FOLLOWING")


def test_pause_action_stops_in_paused_and_resume_goes_to_the_next_waypoint(rig):
    mission, harness = rig
    feedback_log = []
    goal_handle = start_and_arrive(
        harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_PAUSE}), feedback_log)
    assert wait_until(lambda: mission._state.value == "PAUSED")
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])
    assert wait_until(lambda: ("PAUSED", 1) in feedback_log)  # 次の目標の点の番号
    time.sleep(0.5)
    assert mission._state.value == "PAUSED" and len(harness.planner_requests) == 1
    assert call_trigger(harness, harness.resume_client).success
    assert wait_until(lambda: planned_requests_after(harness, 2))
    assert [w.x for w in harness.planner_requests[1].waypoints] == [FINAL_X]
    assert wait_until(lambda: mission._state.value == "FOLLOWING")
    arrive_at(harness, FINAL_X)
    result = harness.result_of(goal_handle).result
    assert result.success and result.reached_count == 2


def test_pause_action_at_the_final_waypoint_finishes_on_resume(rig):
    mission, harness = rig
    goal_handle = harness.send_waypoint_goal([waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_PAUSE)])
    assert wait_until(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_until(lambda: mission._state.value == "PAUSED")
    assert call_trigger(harness, harness.resume_client).success
    result = harness.result_of(goal_handle).result
    assert result.success and result.reached_count == 1
    assert len(harness.planner_requests) == 1  # 計画し直さない
    assert mission._state.value == "IDLE"


def test_wait_action_at_the_final_waypoint_finishes_after_the_wait(rig, controlled_mission_clock):
    mission, harness = rig
    advance_time, arrival_is_running_at_current_time = controlled_mission_clock
    goal_handle = harness.send_waypoint_goal(
        [waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_WAIT, wait_s=0.8)])
    assert wait_until(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_until(lambda: mission._state.value == "WAITING")
    result_future = goal_handle.get_result_async()
    advance_time(0.79)
    assert wait_until(arrival_is_running_at_current_time)
    assert mission._state.value == "WAITING" and not result_future.done()
    advance_time(0.02)
    result = harness.result_of(goal_handle).result
    assert result.success and result.reached_count == 1


def test_pause_service_during_a_wait_pauses_and_resume_waits_out_the_rest(rig, controlled_mission_clock):
    """pause は待機を止めるだけ。resume で残りの秒数を待ってから次の区間を計画する（待機を飛ばさない）。"""
    mission, harness = rig
    advance_time, arrival_is_running_at_current_time = controlled_mission_clock
    start_and_arrive(harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 1.5}))
    assert wait_until(lambda: mission._state.value == "WAITING")
    advance_time(0.5)
    assert wait_until(arrival_is_running_at_current_time)
    assert call_trigger(harness, harness.pause_client).success
    assert wait_until(lambda: mission._state.value == "PAUSED")
    advance_time(2.0)  # 待機の秒数より長く止めても、PAUSED の間は待機が進まない
    assert mission._state.value == "PAUSED" and len(harness.planner_requests) == 1
    assert call_trigger(harness, harness.resume_client).success
    assert wait_until(lambda: mission._state.value == "WAITING")
    advance_time(0.5)
    assert wait_until(arrival_is_running_at_current_time)
    assert mission._state.value == "WAITING"
    assert len(harness.planner_requests) == 1
    advance_time(0.51)
    assert wait_until(lambda: planned_requests_after(harness, 2))
    assert [w.x for w in harness.planner_requests[1].waypoints] == [FINAL_X]


def test_pause_and_resume_during_the_final_wait_does_not_finish_before_the_rest_of_the_wait(
    rig, controlled_mission_clock,
):
    """最後の点の待機を pause → resume しても、残りを待つまで成功にしない（PR #131 のレビュー）。"""
    mission, harness = rig
    advance_time, arrival_is_running_at_current_time = controlled_mission_clock
    goal_handle = harness.send_waypoint_goal(
        [waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_WAIT, wait_s=2.0)])
    assert wait_until(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_until(lambda: mission._state.value == "WAITING")
    assert call_trigger(harness, harness.pause_client).success
    assert wait_until(lambda: mission._state.value == "PAUSED")
    advance_time(3.0)
    assert call_trigger(harness, harness.resume_client).success
    assert wait_until(lambda: mission._state.value == "WAITING")
    result_future = goal_handle.get_result_async()
    advance_time(0.5)
    assert wait_until(arrival_is_running_at_current_time)
    assert mission._state.value == "WAITING"  # まだ成功で終わっていない
    advance_time(0.6)
    assert wait_until(arrival_is_running_at_current_time)
    assert mission._state.value == "WAITING" and not result_future.done()
    advance_time(0.91)
    result = harness.result_of(goal_handle).result
    assert result.success and result.reached_count == 1
    assert len(harness.planner_requests) == 1


def test_cancel_during_a_wait_stops_and_is_canceled(rig):
    mission, harness = rig
    goal_handle = start_and_arrive(
        harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 30.0}))
    assert wait_until(lambda: mission._state.value == "WAITING")
    goal_handle.cancel_goal_async()
    result = harness.result_of(goal_handle)
    assert result.status == GoalStatus.STATUS_CANCELED
    assert mission._state.value == "IDLE"
    assert harness.received_paths[-1].path.poses == []


def test_a_new_goal_preempts_a_wait(rig):
    mission, harness = rig
    start_and_arrive(harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 30.0}))
    assert wait_until(lambda: mission._state.value == "WAITING")
    harness.send_waypoint_goal([waypoint(50.0)])
    assert wait_until(lambda: mission._state.value == "FOLLOWING")


def turn_paths(harness):
    """向き合わせの指示（その場で回る 1 点の経路）。"""
    return [path for path in list(harness.received_paths) if path.is_turn_in_place and path.path.poses]


def aligned_stop_after(harness, turn_path):
    """向き合わせの指示のあとに出た停止指示（poses が空）の path_id。無ければ None。"""
    for path in list(harness.received_paths):
        if path.path_id > turn_path.path_id and not path.path.poses:
            return path.path_id
    return None


def aligned_goal(**fields):
    return two_waypoints({
        "arrival_action": Waypoint.ARRIVAL_STOP, "align_heading": True, "heading_rad": HEADING_RAD, **fields})


def test_alignment_publishes_a_turn_in_place_path_then_plans_the_rest_when_the_controller_says_aligned(rig):
    mission, harness = rig
    harness.is_turn_status_enabled = False  # controller はまだ合ったと言わない
    feedback_log = []
    goal_handle = start_and_arrive(harness, aligned_goal(), feedback_log)
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    assert wait_until(lambda: turn_paths(harness))
    turn_path = turn_paths(harness)[0]
    assert len(turn_path.path.poses) == 1 and not turn_path.waypoint_indices
    orientation = turn_path.path.poses[0].pose.orientation
    assert 2.0 * math.atan2(orientation.z, orientation.w) == pytest.approx(HEADING_RAD)
    assert turn_path.path.poses[0].pose.position.x == pytest.approx(WAYPOINT_X)
    time.sleep(0.5)
    assert mission._state.value == "ALIGNING" and len(harness.planner_requests) == 1
    harness.pose_yaw_rad = HEADING_RAD - 0.05  # fake の controller の許容（0.1 rad）の内
    harness.is_turn_status_enabled = True
    assert wait_until(lambda: planned_requests_after(harness, 2))
    assert ("ALIGNING", 0) in feedback_log
    assert aligned_stop_after(harness, turn_path) is not None  # 回り終えたら向き合わせの指示を止める
    assert wait_until(lambda: mission._state.value == "FOLLOWING")
    arrive_at(harness, FINAL_X)
    assert harness.result_of(goal_handle).result.reached_count == 2


def test_alignment_is_not_complete_while_the_controller_has_not_said_aligned(rig):
    """合否の判定は controller の 1 か所だけ。mission は姿勢の向きを自分では見ない。"""
    mission, harness = rig
    harness.is_turn_status_enabled = False
    start_and_arrive(harness, aligned_goal())
    harness.pose_yaw_rad = HEADING_RAD  # 向きは合っていても、controller が言わなければ完了にしない
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    time.sleep(0.6)
    assert mission._state.value == "ALIGNING" and len(harness.planner_requests) == 1


def test_a_stale_path_end_of_an_older_path_does_not_complete_the_alignment(rig):
    mission, harness = rig
    harness.is_turn_status_enabled = False
    start_and_arrive(harness, aligned_goal())
    assert wait_until(lambda: turn_paths(harness))
    turn_path = turn_paths(harness)[0]
    for older_path_id in (turn_path.path_id - 1, turn_path.path_id + 5):
        message = FollowStatus(session_id=turn_path.session_id, path_id=older_path_id, state=FollowStatus.AT_PATH_END)
        harness.status_publisher.publish(message)
    time.sleep(0.6)
    assert mission._state.value == "ALIGNING" and len(harness.planner_requests) == 1


def test_already_aligned_passes_through_alignment_without_a_timeout(rig):
    _mission, harness = rig
    harness.pose_yaw_rad = HEADING_RAD
    start_and_arrive(harness, aligned_goal())
    assert wait_until(lambda: planned_requests_after(harness, 2))


def test_alignment_never_times_out_and_keeps_waiting_while_the_controller_cannot_turn(rig):
    """障害物で safety_gate・controller が止めていても、時間切れにせず、勝手に次へ進まず、abort も PAUSED もしない。

    状態は feedback の ALIGNING のまま（follow_state に BLOCKED が出る）。理由は controller の状態が変わったときにログへ出る。
    """
    mission, harness = rig
    harness.is_turn_status_enabled = False
    feedback_log = []
    goal_handle = start_and_arrive(harness, aligned_goal(), feedback_log)
    assert wait_until(lambda: turn_paths(harness))
    turn_path = turn_paths(harness)[0]
    blocked = FollowStatus(
        session_id=turn_path.session_id, path_id=turn_path.path_id, state=FollowStatus.BLOCKED)
    warnings = []
    real_logger = mission.get_logger()

    class RecordingLogger:
        def warn(self, message, *args, **kwargs):
            warnings.append(message)
            real_logger.warning(message, *args, **kwargs)

        def __getattr__(self, name):
            return getattr(real_logger, name)

    mission.get_logger = lambda: RecordingLogger()
    try:
        deadline_s = time.monotonic() + 4.0
        while time.monotonic() < deadline_s:
            harness.status_publisher.publish(blocked)
            time.sleep(0.05)
    finally:
        del mission.get_logger
    assert mission._state.value == "ALIGNING"
    assert not goal_handle.get_result_async().done()
    assert len(harness.planner_requests) == 1  # 勝手に次へ進まない
    assert [path for path in harness.received_paths if path.path_id > turn_path.path_id] == []  # 止める指示も出していない
    assert ("ALIGNING", 0) in feedback_log  # 状態はビューアが読む feedback の ALIGNING のまま
    assert any("向き合わせ" in message and "BLOCKED" in message for message in warnings)
    # 障害物が無くなって向きが合えば、そのまま次へ進む
    harness.pose_yaw_rad = HEADING_RAD
    harness.is_turn_status_enabled = True
    assert wait_until(lambda: planned_requests_after(harness, 2))


def test_alignment_has_no_timeout_parameter(rig):
    mission, _harness = rig
    assert not any("align" in name for name in mission._mission_parameters)


def test_alignment_then_wait_then_continue(rig, controlled_mission_clock):
    mission, harness = rig
    advance_time, arrival_is_running_at_current_time = controlled_mission_clock
    feedback_log = []
    harness.is_turn_status_enabled = False
    start_and_arrive(harness, aligned_goal(arrival_action=Waypoint.ARRIVAL_WAIT, wait_s=0.6), feedback_log)
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    harness.pose_yaw_rad = HEADING_RAD
    harness.is_turn_status_enabled = True
    assert wait_until(lambda: mission._state.value == "WAITING")
    advance_time(0.5)
    assert wait_until(arrival_is_running_at_current_time)
    assert mission._state.value == "WAITING" and len(harness.planner_requests) == 1
    advance_time(0.11)
    assert wait_until(lambda: planned_requests_after(harness, 2))
    states = [state for state, _index in feedback_log]
    assert states.index("ALIGNING") < states.index("WAITING")


def test_alignment_then_pause_action_pauses_after_the_turn(rig):
    mission, harness = rig
    harness.is_turn_status_enabled = False
    start_and_arrive(harness, aligned_goal(arrival_action=Waypoint.ARRIVAL_PAUSE))
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    harness.pose_yaw_rad = HEADING_RAD
    harness.is_turn_status_enabled = True
    assert wait_until(lambda: mission._state.value == "PAUSED")
    assert len(harness.planner_requests) == 1
    assert call_trigger(harness, harness.resume_client).success
    assert wait_until(lambda: planned_requests_after(harness, 2))


def test_alignment_at_the_final_waypoint_finishes_after_it(rig):
    mission, harness = rig
    harness.is_turn_status_enabled = False
    goal_handle = harness.send_waypoint_goal([waypoint(
        WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_STOP, align_heading=True, heading_rad=HEADING_RAD)])
    assert wait_until(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    time.sleep(0.4)
    assert mission._state.value == "ALIGNING"  # 回り終えるまで成功にしない
    harness.pose_yaw_rad = HEADING_RAD
    harness.is_turn_status_enabled = True
    result = harness.result_of(goal_handle).result
    assert result.success and result.reached_count == 1
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])


def test_pause_during_alignment_stops_and_resume_turns_again_instead_of_skipping(rig):
    mission, harness = rig
    harness.is_turn_status_enabled = False
    start_and_arrive(harness, aligned_goal())
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    assert call_trigger(harness, harness.pause_client).success
    assert wait_until(lambda: mission._state.value == "PAUSED")
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])  # 回るのを止めた（届くまで待つ）
    turns_before = len(turn_paths(harness))
    assert call_trigger(harness, harness.resume_client).success
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    assert wait_until(lambda: len(turn_paths(harness)) > turns_before)  # もう一度回る指示を出す
    assert len(harness.planner_requests) == 1  # 向き合わせを飛ばして次の点へ進まない
    harness.pose_yaw_rad = HEADING_RAD
    harness.is_turn_status_enabled = True
    assert wait_until(lambda: planned_requests_after(harness, 2))


def test_cancel_during_alignment_stops_and_is_canceled(rig):
    mission, harness = rig
    harness.is_turn_status_enabled = False
    goal_handle = start_and_arrive(harness, aligned_goal())
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    goal_handle.cancel_goal_async()
    assert harness.result_of(goal_handle).status == GoalStatus.STATUS_CANCELED
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])
    assert not harness.received_paths[-1].is_turn_in_place


def test_a_new_goal_preempts_an_alignment(rig):
    mission, harness = rig
    harness.is_turn_status_enabled = False
    start_and_arrive(harness, aligned_goal())
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    harness.send_waypoint_goal([waypoint(5.0), waypoint(6.0)])
    assert wait_until(lambda: mission._state.value == "FOLLOWING")
    assert wait_until(lambda: not harness.received_paths[-1].is_turn_in_place)  # 新しい経路は向き合わせではない


@pytest.mark.parametrize("fields", [
    {"arrival_action": 5},
    {"arrival_action": 255},
    {"arrival_action": Waypoint.ARRIVAL_PASS, "align_heading": True, "heading_rad": 1.0},
    {"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": -1.0},
    {"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 601.0},
    {"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": float("nan")},
    {"arrival_action": Waypoint.ARRIVAL_STOP, "align_heading": True, "heading_rad": float("nan")},
    {"profile": "narrow"},
])
def test_invalid_or_unsupported_goals_are_rejected(rig, fields):
    mission, harness = rig
    for waypoints in (
        [waypoint(WAYPOINT_X, **fields)],  # 最後の点
        [waypoint(WAYPOINT_X), waypoint(FINAL_X, **fields)],
        [waypoint(WAYPOINT_X, **fields), waypoint(FINAL_X)],  # 中間の点
    ):
        goal_handle = harness.send_waypoint_goal(waypoints)
        assert not goal_handle.accepted
    assert mission._state.value == "IDLE"
    assert not harness.planner_requests


def test_a_valid_goal_with_every_supported_action_is_accepted(rig):
    _mission, harness = rig
    goal_handle = harness.send_waypoint_goal([
        waypoint(1.0, arrival_action=Waypoint.ARRIVAL_STOP),
        waypoint(2.0, arrival_action=Waypoint.ARRIVAL_WAIT, wait_s=600.0),
        waypoint(3.0, arrival_action=Waypoint.ARRIVAL_PAUSE, align_heading=True, heading_rad=-2.0),
        waypoint(3.5, arrival_action=Waypoint.ARRIVAL_MANUAL, align_heading=True, heading_rad=0.5),
        waypoint(4.0, arrival_action=Waypoint.ARRIVAL_MANUAL),
    ])
    assert goal_handle.accepted


def requested_x_positions(harness, call_index):
    return [requested.x for requested in harness.planner_requests[call_index].waypoints]


def test_a_default_goal_is_planned_as_one_segment_through_every_waypoint(rig):
    _mission, harness = rig
    harness.send_waypoint_goal([waypoint(5.0), waypoint(WAYPOINT_X), waypoint(FINAL_X)])
    assert wait_until(lambda: harness.non_empty_paths())
    assert requested_x_positions(harness, 0) == [5.0, WAYPOINT_X, FINAL_X]


def test_the_route_to_a_stopping_waypoint_ends_there_so_the_controller_decelerates_into_it(rig):
    """止まる点で経路が終わる（最後の点の今の動き）。点を通り過ぎた先まで一続きに計画しない。"""
    _mission, harness = rig
    feedback_log = []
    goal_handle = harness.send_waypoint_goal([
        waypoint(5.0),
        waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_WAIT, wait_s=0.5),
        waypoint(15.0),
        waypoint(FINAL_X)], feedback_log)
    assert wait_until(lambda: harness.non_empty_paths())
    assert requested_x_positions(harness, 0) == [5.0, WAYPOINT_X]
    assert harness.non_empty_paths()[0].path.poses[-1].pose.position.x == WAYPOINT_X
    arrive_at(harness, 5.0)
    assert wait_until(lambda: ("FOLLOWING", 1) in feedback_log)  # 点 0 を通過して点 1 へ
    arrive_at(harness, WAYPOINT_X)
    assert wait_until(lambda: planned_requests_after(harness, 2))
    assert requested_x_positions(harness, 1) == [15.0, FINAL_X]  # 次の区間は次の止まる点（最後）まで
    arrive_at(harness, 15.0)
    assert wait_until(lambda: ("FOLLOWING", 3) in feedback_log)
    arrive_at(harness, FINAL_X)
    assert harness.result_of(goal_handle).result.reached_count == 4


def test_a_stopping_waypoint_is_not_reached_at_0_7_m_but_is_at_0_4_m(rig):
    mission, harness = rig
    harness.send_waypoint_goal(two_waypoints({"arrival_action": Waypoint.ARRIVAL_STOP}))
    assert wait_until(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X - 0.7)
    time.sleep(0.5)
    assert mission._state.value == "FOLLOWING" and len(harness.planner_requests) == 1
    arrive_at(harness, WAYPOINT_X - 0.4)
    assert wait_until(lambda: planned_requests_after(harness, 2))


def test_an_explicit_arrival_radius_on_a_stopping_waypoint_wins(rig):
    _mission, harness = rig
    harness.send_waypoint_goal(two_waypoints({"arrival_action": Waypoint.ARRIVAL_STOP, "arrival_radius_m": 0.2}))
    assert wait_until(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X - 0.4)
    time.sleep(0.5)
    assert len(harness.planner_requests) == 1
    arrive_at(harness, WAYPOINT_X - 0.1)
    assert wait_until(lambda: planned_requests_after(harness, 2))
