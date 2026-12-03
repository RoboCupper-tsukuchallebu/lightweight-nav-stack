"""到着時の行動（PASS / STOP / WAIT / PAUSE）の mission_node 試験（Issue #108 PR 1）。

向き合わせ（align_heading）は controller が対応するまで送信時に拒否する（拒否の試験だけを持つ）。

fake の PlanPath サーバと姿勢で動かす。姿勢（pose_x）を試験が動かして「到着」を作る。
fake の planner は waypoint ごとに index 1..n の経路を返し、停止指示は poses が空の経路。
"""

import time

import pytest
from action_msgs.msg import GoalStatus
from test_mission_node import call_trigger, wait_until

from lightnav_msgs.msg import Waypoint

WAYPOINT_X = 10.0
FINAL_X = 20.0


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


def test_wait_holds_the_stop_for_wait_s_then_continues(rig):
    mission, harness = rig
    feedback_log = []
    goal_handle = start_and_arrive(
        harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 1.0}), feedback_log)
    arrived_s = time.monotonic()
    assert wait_until(lambda: mission._state.value == "WAITING")
    assert wait_until(lambda: harness.received_paths[-1].path.poses == [])
    time.sleep(0.5)
    assert mission._state.value == "WAITING"
    assert len(harness.planner_requests) == 1  # 待っている間は次の区間を計画しない
    assert wait_until(lambda: planned_requests_after(harness, 2))
    assert time.monotonic() - arrived_s >= 0.9
    assert wait_until(lambda: mission._state.value == "FOLLOWING")
    assert ("WAITING", 0) in feedback_log  # 待機中の点の番号を出す
    arrive_at(harness, FINAL_X)
    assert harness.result_of(goal_handle).result.success


def test_a_wait_longer_than_the_plan_timeout_does_not_trip_the_watchdog(rig):
    """FollowStatus が来なくても（停止経路を出しているので当然）、待機中は途絶として abort しない。"""
    mission, harness = rig
    start_and_arrive(harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 3.0}))
    time.sleep(2.6)  # fixture の plan_timeout_s（2.0 s）より長い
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


def test_wait_action_at_the_final_waypoint_finishes_after_the_wait(rig):
    mission, harness = rig
    goal_handle = harness.send_waypoint_goal(
        [waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_WAIT, wait_s=0.8)])
    assert wait_until(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_until(lambda: mission._state.value == "WAITING")
    result = harness.result_of(goal_handle).result
    assert result.success and result.reached_count == 1


def test_pause_service_during_a_wait_pauses_and_resume_waits_out_the_rest(rig):
    """pause は待機を止めるだけ。resume で残りの秒数を待ってから次の区間を計画する（待機を飛ばさない）。"""
    mission, harness = rig
    start_and_arrive(harness, two_waypoints({"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 1.5}))
    assert wait_until(lambda: mission._state.value == "WAITING")
    assert call_trigger(harness, harness.pause_client).success
    assert wait_until(lambda: mission._state.value == "PAUSED")
    time.sleep(2.0)  # 待機の秒数より長く止めても、PAUSED の間は待機が進まない
    assert mission._state.value == "PAUSED" and len(harness.planner_requests) == 1
    assert call_trigger(harness, harness.resume_client).success
    assert wait_until(lambda: mission._state.value == "WAITING")
    resumed_s = time.monotonic()
    assert len(harness.planner_requests) == 1
    assert wait_until(lambda: planned_requests_after(harness, 2))
    assert time.monotonic() - resumed_s >= 0.2  # 残りを待ってから計画する
    assert [w.x for w in harness.planner_requests[1].waypoints] == [FINAL_X]


def test_pause_and_resume_during_the_final_wait_does_not_finish_before_the_rest_of_the_wait(rig):
    """最後の点の待機を pause → resume しても、残りを待つまで成功にしない（PR #131 のレビュー）。"""
    mission, harness = rig
    goal_handle = harness.send_waypoint_goal(
        [waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_WAIT, wait_s=2.0)])
    assert wait_until(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_until(lambda: mission._state.value == "WAITING")
    assert call_trigger(harness, harness.pause_client).success
    assert wait_until(lambda: mission._state.value == "PAUSED")
    assert call_trigger(harness, harness.resume_client).success
    resumed_s = time.monotonic()
    assert wait_until(lambda: mission._state.value == "WAITING")
    time.sleep(0.5)
    assert mission._state.value == "WAITING"  # まだ成功で終わっていない
    result = harness.result_of(goal_handle).result
    assert time.monotonic() - resumed_s >= 1.0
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


@pytest.mark.parametrize("fields", [
    {"arrival_action": 5},
    {"arrival_action": 255},
    {"arrival_action": Waypoint.ARRIVAL_PASS, "align_heading": True, "heading_rad": 1.0},
    {"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": -1.0},
    {"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 601.0},
    {"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": float("nan")},
    {"arrival_action": Waypoint.ARRIVAL_STOP, "align_heading": True, "heading_rad": float("nan")},
    # 向き合わせは controller にその場で向きを合わせるモードができるまで未対応（PR #131 のレビュー）
    {"arrival_action": Waypoint.ARRIVAL_STOP, "align_heading": True, "heading_rad": 1.0},
    {"arrival_action": Waypoint.ARRIVAL_WAIT, "wait_s": 1.0, "align_heading": True, "heading_rad": 1.0},
    {"arrival_action": Waypoint.ARRIVAL_PAUSE, "align_heading": True, "heading_rad": -2.0},
    {"arrival_action": Waypoint.ARRIVAL_MANUAL},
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
        waypoint(3.0, arrival_action=Waypoint.ARRIVAL_PAUSE),
        waypoint(4.0),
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
