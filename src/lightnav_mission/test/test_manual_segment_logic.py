"""手動区間（ARRIVAL_MANUAL、Issue #108 PR 3）の純関数と状態遷移の試験。ROS のノードは動かさない。"""

from types import SimpleNamespace

import pytest
from lightnav_mission.mission_logic import (
    ARRIVAL_MANUAL,
    ARRIVAL_PASS,
    ARRIVAL_WAIT,
    LOCALIZATION_STATE_UNKNOWN,
    LOCALIZATION_STATES_REFUSING_MANUAL_RESUME,
    MissionEvent,
    MissionState,
    PauseDecision,
    decide_pause,
    find_goal_problem,
    find_manual_resume_refusal,
    is_stopping_arrival,
    next_state,
    segment_end_index,
)
from lightnav_mission.mission_node import ArrivalProgress

from lightnav_msgs.msg import LocalizationStatus

TRACKING = LocalizationStatus.TRACKING


def make_waypoint(**overrides):
    fields = {
        "x": 1.0, "y": 2.0, "arrival_radius_m": 0.0, "profile": "", "arrival_action": ARRIVAL_PASS,
        "wait_s": 0.0, "align_heading": False, "heading_rad": 0.0,
    }
    fields.update(overrides)
    return SimpleNamespace(**fields)


def test_refusing_localization_states_match_the_message_constants():
    assert LOCALIZATION_STATES_REFUSING_MANUAL_RESUME == {
        LocalizationStatus.INITIALIZING: "INITIALIZING",
        LocalizationStatus.LOST: "LOST",
        LocalizationStatus.INPUT_STALE: "INPUT_STALE",
    }


@pytest.mark.parametrize("state", [MissionState.FOLLOWING, MissionState.ALIGNING])
def test_arriving_at_a_manual_waypoint_enters_manual(state):
    assert next_state(state, MissionEvent.MANUAL_STARTED) is MissionState.MANUAL


def test_a_pause_resumed_right_at_the_arrival_enters_manual_instead_of_skipping_it():
    assert next_state(MissionState.PAUSED, MissionEvent.MANUAL_STARTED) is MissionState.MANUAL


@pytest.mark.parametrize("state", [
    MissionState.IDLE, MissionState.PLANNING, MissionState.WAITING])
def test_manual_is_not_entered_from_other_states(state):
    assert next_state(state, MissionEvent.MANUAL_STARTED) is state


def test_leaving_manual_plans_the_next_segment():
    assert next_state(MissionState.MANUAL, MissionEvent.MANUAL_RESUMED) is MissionState.PLANNING


def test_leaving_manual_at_the_final_waypoint_finishes():
    assert next_state(MissionState.MANUAL, MissionEvent.FINAL_REACHED) is MissionState.IDLE


def test_a_new_goal_preempts_manual():
    assert next_state(MissionState.MANUAL, MissionEvent.GOAL_ACCEPTED) is MissionState.PLANNING


@pytest.mark.parametrize("event", [MissionEvent.CANCEL, MissionEvent.ABORT])
def test_cancel_and_abort_end_manual(event):
    assert next_state(MissionState.MANUAL, event) is MissionState.IDLE


@pytest.mark.parametrize("event", [
    MissionEvent.PAUSE, MissionEvent.RESUME, MissionEvent.PLAN_SUCCEEDED, MissionEvent.ARRIVAL_COMPLETED,
    MissionEvent.WAIT_STARTED, MissionEvent.ALIGN_STARTED])
def test_manual_ignores_other_events(event):
    """MANUAL の pause は遷移しない（サービスが断るか、受け付けた resume_manual を取り消す）。resume は resume_manual と同じ道を通る。"""
    assert next_state(MissionState.MANUAL, event) is MissionState.MANUAL


@pytest.mark.parametrize("state", [
    MissionState.FOLLOWING, MissionState.PLANNING, MissionState.PAUSED, MissionState.ALIGNING, MissionState.WAITING])
@pytest.mark.parametrize("is_manual_resume_requested", [False, True])
def test_pause_is_accepted_while_a_goal_drives_or_waits(state, is_manual_resume_requested):
    assert decide_pause(state, is_manual_resume_requested) is PauseDecision.PAUSE


def test_pause_in_manual_cancels_an_accepted_resume_manual_that_is_not_yet_done():
    """X を受け付けてから次の tick までの Y: 抜ける要求を取り消す（断ると、そのあと走り出す）。"""
    assert decide_pause(MissionState.MANUAL, True) is PauseDecision.CANCEL_MANUAL_RESUME


def test_pause_in_manual_without_a_request_is_refused():
    assert decide_pause(MissionState.MANUAL, False) is PauseDecision.REFUSE


@pytest.mark.parametrize("is_manual_resume_requested", [False, True])
def test_pause_without_a_goal_is_refused(is_manual_resume_requested):
    assert decide_pause(MissionState.IDLE, is_manual_resume_requested) is PauseDecision.REFUSE


def test_every_state_has_a_pause_decision():
    for state in MissionState:
        assert isinstance(decide_pause(state, False), PauseDecision)


def test_manual_resumed_does_nothing_outside_manual():
    for state in MissionState:
        if state is not MissionState.MANUAL:
            assert next_state(state, MissionEvent.MANUAL_RESUMED) is state


def test_a_manual_waypoint_is_a_stopping_waypoint_and_ends_the_segment():
    assert is_stopping_arrival(ARRIVAL_MANUAL, False, is_final=False)
    waypoints = [make_waypoint(), make_waypoint(arrival_action=ARRIVAL_MANUAL), make_waypoint()]
    assert segment_end_index(waypoints, 0) == 1
    assert segment_end_index(waypoints, 2) == 2


def test_manual_goals_are_accepted_with_and_without_alignment():
    assert find_goal_problem([make_waypoint(arrival_action=ARRIVAL_MANUAL)], 0) is None
    assert find_goal_problem([
        make_waypoint(arrival_action=ARRIVAL_MANUAL, align_heading=True, heading_rad=1.0), make_waypoint()], 0) is None


def resume_refusal(state=MissionState.MANUAL, localization_state=TRACKING, is_subscribed=True,
                   is_pose_fresh=True, has_next_waypoint=True):
    return find_manual_resume_refusal(state, localization_state, is_subscribed, is_pose_fresh, has_next_waypoint)


def test_resume_is_allowed_in_manual_while_tracking_with_a_fresh_pose():
    assert resume_refusal() is None


@pytest.mark.parametrize("state", [state for state in MissionState if state is not MissionState.MANUAL])
def test_resume_is_refused_outside_manual_with_the_state_in_the_reason(state):
    refusal = resume_refusal(state=state)
    assert refusal and "MANUAL" in refusal and state.value in refusal


@pytest.mark.parametrize("localization_state, name", [
    (LocalizationStatus.LOST, "LOST"),
    (LocalizationStatus.INPUT_STALE, "INPUT_STALE"),
    (LocalizationStatus.INITIALIZING, "INITIALIZING"),
])
def test_resume_is_refused_while_localization_cannot_plan(localization_state, name):
    assert name in resume_refusal(localization_state=localization_state)


@pytest.mark.parametrize("localization_state", [
    LocalizationStatus.TRACKING, LocalizationStatus.GPS_ONLY, LocalizationStatus.ODOM_ONLY])
def test_resume_is_allowed_in_localization_states_that_can_plan(localization_state):
    assert resume_refusal(localization_state=localization_state) is None


def test_resume_is_refused_before_the_localization_status_arrives():
    assert "受信" in resume_refusal(localization_state=LOCALIZATION_STATE_UNKNOWN)


def test_without_a_localization_status_subscription_only_the_pose_is_checked():
    assert resume_refusal(localization_state=LOCALIZATION_STATE_UNKNOWN, is_subscribed=False) is None
    assert resume_refusal(localization_state=LOCALIZATION_STATE_UNKNOWN, is_subscribed=False, is_pose_fresh=False)


def test_resume_is_refused_with_a_stale_pose():
    assert "姿勢" in resume_refusal(is_pose_fresh=False)


def test_the_final_manual_waypoint_finishes_without_checking_localization():
    """次の点が無ければ計画しないので、自己位置を問わない（LOST でも完了にできる）。"""
    assert resume_refusal(localization_state=LocalizationStatus.LOST, is_pose_fresh=False,
                          has_next_waypoint=False) is None
    assert resume_refusal(state=MissionState.FOLLOWING, has_next_waypoint=False)


def make_progress(**overrides):
    fields = {
        "waypoint_index": 1, "action": ARRIVAL_MANUAL, "wait_s": 0.0, "heading_rad": None,
        "phase_started_s": 0.0, "is_turning": False,
    }
    fields.update(overrides)
    return ArrivalProgress(**fields)


def test_a_pause_right_after_arriving_at_a_manual_waypoint_keeps_the_manual_segment():
    progress = make_progress()
    assert progress.suspended(now_s=5.0) == progress


def test_a_pause_while_turning_before_a_manual_segment_turns_again():
    progress = make_progress(heading_rad=1.0, is_turning=True)
    assert progress.suspended(now_s=5.0) == progress


def test_a_finished_wait_is_still_dropped_on_pause():
    assert make_progress(action=ARRIVAL_WAIT, wait_s=0.0).suspended(now_s=5.0) is None
