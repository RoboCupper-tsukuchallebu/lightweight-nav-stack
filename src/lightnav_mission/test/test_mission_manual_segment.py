"""手動区間（ARRIVAL_MANUAL、Issue #108 PR 3）の mission_node 試験。

MANUAL の点に着いたら止まって（停止経路）MANUAL に入り、経路を出さない。`/lightnav/mission/resume_manual`
（MANUAL 中は `/lightnav/mission/resume` も同じ検査で）で、今の位置から次の点へ計画し直して続ける。
fake の planner・姿勢・controller は test_mission_node の Harness。自己位置の状態は試験が LocalizationStatus を出す。
"""

import time

import pytest
from action_msgs.msg import GoalStatus
from std_srvs.srv import Trigger
from test_mission_arrival_actions import (
    FINAL_X,
    HEADING_RAD,
    WAYPOINT_X,
    arrive_at,
    planned_requests_after,
    stop_paths,
    turn_paths,
    waypoint,
)
from test_mission_node import call_trigger, wait_until

from lightnav_msgs.msg import LocalizationStatus, Waypoint

MANUAL_X = 12.0  # 手動で動かした先（MANUAL の点 WAYPOINT_X と次の点 FINAL_X の間）
LONGER_THAN_PLAN_TIMEOUT_S = 2.6  # fixture の plan_timeout_s（2.0 s）より長い

# CI と共有のビルド機は executor が遅れることがある（既存の試験の 5 s で間欠的に落ちるのを確かめた）。この試験の待ちは長めにする。
SLOW_EXECUTOR_TIMEOUT_S = 10.0


def wait_long(predicate):
    return wait_until(predicate, SLOW_EXECUTOR_TIMEOUT_S)


@pytest.fixture
def manual_rig(rig):
    mission, harness = rig
    harness.is_path_status_enabled = True
    harness.resume_manual_client = harness.create_client(Trigger, "/lightnav/mission/resume_manual")
    assert harness.resume_manual_client.wait_for_service(timeout_sec=5.0)
    set_localization(mission, harness, LocalizationStatus.TRACKING)
    return mission, harness


@pytest.fixture
def fresh_manual_rig(manual_rig, monkeypatch):
    mission, harness = manual_rig
    # These cases exercise manual transitions with healthy inputs, not pose aging.
    frozen_time_s = mission._now_s()
    monkeypatch.setattr(mission, "_now_s", lambda: frozen_time_s)
    assert wait_long(lambda: mission._latest_pose_time_s == frozen_time_s)
    return mission, harness


def set_localization(mission, harness, state):
    harness.localization_publisher.publish(LocalizationStatus(state=state))
    assert wait_long(lambda: mission._localization_state == state)


def manual_goal(**fields):
    return [waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_MANUAL, **fields), waypoint(FINAL_X)]


def start_and_enter_manual(mission, harness, waypoints, feedback_log=None):
    goal_handle = harness.send_waypoint_goal(waypoints, feedback_log)
    assert wait_long(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_long(lambda: mission._state.value == "MANUAL")
    return goal_handle


def resume_manual(harness):
    return call_trigger(harness, harness.resume_manual_client)


def test_arriving_at_a_manual_waypoint_stops_and_enters_manual(fresh_manual_rig):
    mission, harness = fresh_manual_rig
    feedback_log = []
    start_and_enter_manual(mission, harness, manual_goal(), feedback_log)
    assert wait_long(lambda: harness.received_paths[-1].path.poses == [])
    assert harness.planner_requests[0].waypoints[-1].x == WAYPOINT_X  # 経路は MANUAL の点で終わる（減速して着く）
    assert wait_long(lambda: ("MANUAL", 1) in feedback_log)  # 抜けたら向かう点の番号


def test_manual_sends_no_path_and_does_not_abort_while_the_robot_is_driven_by_hand(manual_rig):
    """MANUAL の間は経路を出さない（nav の /cmd_vel は 0 のまま）。FollowStatus が来なくても途絶で abort しない。"""
    mission, harness = manual_rig
    goal_handle = start_and_enter_manual(mission, harness, manual_goal())
    assert wait_long(lambda: harness.received_paths[-1].path.poses == [])
    path_count = len(harness.received_paths)
    arrive_at(harness, FINAL_X)  # 手で次の点まで動かしても、到達にしない
    time.sleep(LONGER_THAN_PLAN_TIMEOUT_S)
    assert mission._state.value == "MANUAL"
    assert len(harness.received_paths) == path_count
    assert len(harness.planner_requests) == 1
    assert not goal_handle.get_result_async().done()


def test_resume_manual_replans_from_the_current_pose_to_the_next_waypoint(fresh_manual_rig):
    mission, harness = fresh_manual_rig
    goal_handle = start_and_enter_manual(mission, harness, manual_goal())
    arrive_at(harness, MANUAL_X)  # 手で動かした
    assert wait_long(lambda: mission._latest_pose.pose.position.x == MANUAL_X)
    response = resume_manual(harness)
    assert response.success and response.message == ""
    assert wait_long(lambda: planned_requests_after(harness, 2))
    assert harness.planner_requests[1].start.pose.position.x == MANUAL_X
    assert [requested.x for requested in harness.planner_requests[1].waypoints] == [FINAL_X]
    assert wait_long(lambda: mission._state.value == "FOLLOWING")
    arrive_at(harness, FINAL_X)
    result = harness.result_of(goal_handle, SLOW_EXECUTOR_TIMEOUT_S).result
    assert result.success and result.reached_count == 2


def test_resume_service_also_leaves_manual(fresh_manual_rig):
    """ビューアの再開（既存の resume）でも手動区間から戻せる（Issue #108 決定 2、仮）。"""
    mission, harness = fresh_manual_rig
    start_and_enter_manual(mission, harness, manual_goal())
    assert call_trigger(harness, harness.resume_client).success
    assert wait_long(lambda: planned_requests_after(harness, 2))
    assert wait_long(lambda: mission._state.value == "FOLLOWING")


@pytest.mark.parametrize("localization_state, name", [
    (LocalizationStatus.LOST, "LOST"),
    (LocalizationStatus.INPUT_STALE, "INPUT_STALE"),
    (LocalizationStatus.INITIALIZING, "INITIALIZING"),
])
def test_resume_manual_is_refused_with_a_reason_while_localization_cannot_plan(fresh_manual_rig, localization_state, name):
    mission, harness = fresh_manual_rig
    start_and_enter_manual(mission, harness, manual_goal())
    set_localization(mission, harness, localization_state)
    for client in (harness.resume_manual_client, harness.resume_client):
        response = call_trigger(harness, client)
        assert not response.success and name in response.message
    time.sleep(0.4)
    assert mission._state.value == "MANUAL" and len(harness.planner_requests) == 1
    set_localization(mission, harness, LocalizationStatus.TRACKING)  # 戻れば受け付ける
    assert resume_manual(harness).success
    assert wait_long(lambda: planned_requests_after(harness, 2))


def test_resume_manual_is_refused_with_a_stale_pose(manual_rig):
    mission, harness = manual_rig
    start_and_enter_manual(mission, harness, manual_goal())
    harness.is_pose_published = False
    time.sleep(0.8)  # pose_timeout_s（0.5 s）より長い
    response = resume_manual(harness)
    assert not response.success and "姿勢" in response.message
    assert mission._state.value == "MANUAL"
    harness.is_pose_published = True
    assert wait_long(lambda: resume_manual(harness).success)


@pytest.mark.parametrize("state_before", ["IDLE", "FOLLOWING"])
def test_resume_manual_is_refused_outside_manual(fresh_manual_rig, state_before):
    mission, harness = fresh_manual_rig
    if state_before == "FOLLOWING":
        harness.send_waypoint_goal([waypoint(FINAL_X)])
        assert wait_long(lambda: mission._state.value == "FOLLOWING")
    response = resume_manual(harness)
    assert not response.success and "MANUAL" in response.message and state_before in response.message
    time.sleep(0.3)
    assert mission._state.value == state_before
    assert len(harness.planner_requests) == (1 if state_before == "FOLLOWING" else 0)


def test_resume_manual_is_refused_while_paused(fresh_manual_rig):
    """X は手動区間からの復帰だけ。PAUSED からの再開はビューアの resume（統括の仮の決定）。"""
    mission, harness = fresh_manual_rig
    harness.send_waypoint_goal([waypoint(FINAL_X)])
    assert wait_long(lambda: mission._state.value == "FOLLOWING")
    assert call_trigger(harness, harness.pause_client).success
    assert wait_long(lambda: mission._state.value == "PAUSED")
    response = resume_manual(harness)
    assert not response.success and "PAUSED" in response.message
    time.sleep(0.3)
    assert mission._state.value == "PAUSED"


def test_the_final_manual_waypoint_succeeds_after_resume_manual_without_planning(fresh_manual_rig):
    mission, harness = fresh_manual_rig
    goal_handle = harness.send_waypoint_goal([waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_MANUAL)])
    assert wait_long(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_long(lambda: mission._state.value == "MANUAL")
    time.sleep(0.4)
    assert not goal_handle.get_result_async().done()  # 着いただけでは成功にしない
    set_localization(mission, harness, LocalizationStatus.LOST)  # 計画しないので、自己位置は問わない
    assert resume_manual(harness).success
    result = harness.result_of(goal_handle, SLOW_EXECUTOR_TIMEOUT_S).result
    assert result.success and result.reached_count == 1
    assert len(harness.planner_requests) == 1
    assert mission._state.value == "IDLE"
    assert wait_long(lambda: harness.received_paths[-1].path.poses == [])


def test_pause_is_refused_in_manual_with_a_reason(fresh_manual_rig):
    mission, harness = fresh_manual_rig
    start_and_enter_manual(mission, harness, manual_goal())
    path_count = len(harness.received_paths)
    response = call_trigger(harness, harness.pause_client)
    assert not response.success and "MANUAL" in response.message
    time.sleep(0.4)
    assert mission._state.value == "MANUAL" and len(harness.received_paths) == path_count
    assert resume_manual(harness).success  # pause の要求が残って次の区間を止めることはない
    assert wait_long(lambda: mission._state.value == "FOLLOWING")


def test_pause_right_after_an_accepted_resume_manual_cancels_it_and_keeps_the_robot_stopped(fresh_manual_rig):
    """X を受け付けてから次の tick までに届いた Y（pause）を断らない。抜ける要求を取り消して、手動区間のまま止まる。

    handler を直接続けて呼ぶ（サービスの往復は tick より遅いことがある）。tick が間に入ったときは、
    抜けた直後の pause として PAUSED になる。どちらでも経路を出さずに止まっている。
    """
    mission, harness = fresh_manual_rig
    start_and_enter_manual(mission, harness, manual_goal())
    resume_response = mission._on_resume_manual(Trigger.Request(), Trigger.Response())
    pause_response = mission._on_pause(Trigger.Request(), Trigger.Response())
    assert resume_response.success
    assert pause_response.success
    time.sleep(0.5)  # 走り出すなら計画が済んで経路が出ている時間
    assert mission._state.value in ("MANUAL", "PAUSED")
    assert harness.received_paths[-1].path.poses == []
    if mission._state.value == "MANUAL":
        assert "取り消" in pause_response.message
        assert len(harness.planner_requests) == 1
        assert resume_manual(harness).success  # 取り消したあとも、もう一度 X で抜けられる
        assert wait_long(lambda: mission._state.value == "FOLLOWING")


def test_cancel_in_manual_stops_and_is_canceled(fresh_manual_rig):
    mission, harness = fresh_manual_rig
    goal_handle = start_and_enter_manual(mission, harness, manual_goal())
    goal_handle.cancel_goal_async()
    result = harness.result_of(goal_handle, SLOW_EXECUTOR_TIMEOUT_S)
    assert result.status == GoalStatus.STATUS_CANCELED and not result.result.success
    assert mission._state.value == "IDLE"
    assert wait_long(lambda: harness.received_paths[-1].path.poses == [])
    assert not resume_manual(harness).success


def test_a_new_goal_preempts_manual(fresh_manual_rig):
    mission, harness = fresh_manual_rig
    first_goal = start_and_enter_manual(mission, harness, manual_goal())
    harness.send_waypoint_goal([waypoint(50.0)])
    assert wait_long(lambda: mission._state.value == "FOLLOWING")
    assert harness.result_of(first_goal, SLOW_EXECUTOR_TIMEOUT_S).status == GoalStatus.STATUS_ABORTED
    assert not resume_manual(harness).success


def test_deactivate_in_manual_stops_and_returns_to_idle(fresh_manual_rig):
    mission, harness = fresh_manual_rig
    goal_handle = start_and_enter_manual(mission, harness, manual_goal())
    path_count = len(harness.received_paths)
    mission.trigger_deactivate()
    assert wait_long(lambda: len(harness.received_paths) > path_count)
    assert harness.received_paths[-1].path.poses == []
    assert mission._state.value == "IDLE"
    assert not harness.result_of(goal_handle, SLOW_EXECUTOR_TIMEOUT_S).result.success


def test_an_accepted_resume_does_not_carry_over_to_the_next_manual_waypoint(fresh_manual_rig):
    """2 つ目の MANUAL の点では、また止まって X を待つ（前の要求で勝手に自動へ戻らない）。"""
    mission, harness = fresh_manual_rig
    second_manual_x = 15.0
    start_and_enter_manual(mission, harness, [
        waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_MANUAL),
        waypoint(second_manual_x, arrival_action=Waypoint.ARRIVAL_MANUAL),
        waypoint(FINAL_X)])
    assert resume_manual(harness).success
    assert wait_long(lambda: mission._state.value == "FOLLOWING")
    arrive_at(harness, second_manual_x)
    assert wait_long(lambda: mission._state.value == "MANUAL")
    time.sleep(0.5)
    assert mission._state.value == "MANUAL" and len(harness.planner_requests) == 2


def test_alignment_then_manual(fresh_manual_rig):
    mission, harness = fresh_manual_rig
    harness.is_turn_status_enabled = False
    goal_handle = harness.send_waypoint_goal(manual_goal(align_heading=True, heading_rad=HEADING_RAD))
    assert wait_long(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_long(lambda: mission._state.value == "ALIGNING")
    assert not resume_manual(harness).success  # 回り終えるまで手動区間ではない
    harness.pose_yaw_rad = HEADING_RAD
    harness.is_turn_status_enabled = True
    assert wait_long(lambda: mission._state.value == "MANUAL")
    turn_path = turn_paths(harness)[-1]
    assert wait_long(lambda: harness.received_paths[-1].path_id > turn_path.path_id)
    assert harness.received_paths[-1].path.poses == []  # 回るのを止めてから手動区間
    assert resume_manual(harness).success
    arrive_at(harness, FINAL_X)
    assert harness.result_of(goal_handle, SLOW_EXECUTOR_TIMEOUT_S).result.success


def test_a_large_correction_in_manual_does_not_replan(fresh_manual_rig):
    mission, harness = fresh_manual_rig
    start_and_enter_manual(mission, harness, manual_goal())
    stops_before = len(stop_paths(harness))
    harness.localization_publisher.publish(LocalizationStatus(
        state=LocalizationStatus.TRACKING, is_large_correction=True))
    assert wait_long(lambda: mission._was_large_correction)
    time.sleep(0.6)
    assert mission._state.value == "MANUAL" and len(harness.planner_requests) == 1
    assert len(stop_paths(harness)) == stops_before
