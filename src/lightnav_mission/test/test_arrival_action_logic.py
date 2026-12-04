"""到着時の行動（Issue #108 PR 1）の純関数と状態遷移の試験。ROS には依存しない。"""

import math
from types import SimpleNamespace

import pytest
from lightnav_mission.mission_logic import (
    ARRIVAL_MANUAL,
    ARRIVAL_PASS,
    ARRIVAL_PAUSE,
    ARRIVAL_STOP,
    ARRIVAL_WAIT,
    MAX_WAIT_S,
    MissionEvent,
    MissionState,
    effective_arrival_action,
    find_goal_problem,
    find_unsupported_feature,
    find_waypoint_problem,
    has_elapsed,
    is_stopping_arrival,
    next_state,
    quaternion_from_yaw,
    segment_end_index,
)


def make_waypoint(**overrides):
    fields = {
        "x": 1.0, "y": 2.0, "arrival_radius_m": 0.0, "profile": "", "arrival_action": ARRIVAL_PASS,
        "wait_s": 0.0, "align_heading": False, "heading_rad": 0.0}
    return SimpleNamespace(**{**fields, **overrides})


def test_action_constants_match_the_message():
    from lightnav_msgs.msg import Waypoint
    assert (ARRIVAL_PASS, ARRIVAL_STOP, ARRIVAL_WAIT, ARRIVAL_PAUSE, ARRIVAL_MANUAL) == (
        Waypoint.ARRIVAL_PASS, Waypoint.ARRIVAL_STOP, Waypoint.ARRIVAL_WAIT,
        Waypoint.ARRIVAL_PAUSE, Waypoint.ARRIVAL_MANUAL)


def test_default_waypoint_is_valid():
    assert find_waypoint_problem(make_waypoint()) is None


@pytest.mark.parametrize("overrides", [
    {"arrival_action": 5},
    {"arrival_action": 255},
    {"arrival_action": ARRIVAL_PASS, "align_heading": True},
    {"arrival_action": ARRIVAL_WAIT, "wait_s": -0.1},
    {"arrival_action": ARRIVAL_WAIT, "wait_s": MAX_WAIT_S + 0.1},
    {"arrival_action": ARRIVAL_WAIT, "wait_s": math.nan},
    {"arrival_action": ARRIVAL_WAIT, "wait_s": math.inf},
    {"wait_s": -1.0},
    {"arrival_action": ARRIVAL_STOP, "align_heading": True, "heading_rad": math.nan},
    {"x": math.nan},
    {"y": math.inf},
    {"arrival_radius_m": -0.1},
    {"arrival_radius_m": math.nan},
])
def test_waypoint_contract_violations_are_reported(overrides):
    assert find_waypoint_problem(make_waypoint(**overrides))


@pytest.mark.parametrize("overrides", [
    {"arrival_action": ARRIVAL_STOP},
    {"arrival_action": ARRIVAL_WAIT, "wait_s": 0.0},
    {"arrival_action": ARRIVAL_WAIT, "wait_s": MAX_WAIT_S},
    {"arrival_action": ARRIVAL_PAUSE},
    {"arrival_action": ARRIVAL_MANUAL},
    {"arrival_action": ARRIVAL_STOP, "align_heading": True, "heading_rad": -3.0},
    {"arrival_action": ARRIVAL_WAIT, "wait_s": 3.0, "align_heading": True, "heading_rad": 1.0},
    {"arrival_action": ARRIVAL_PAUSE, "align_heading": True, "heading_rad": 1.0},
    {"profile": "narrow"},
])
def test_valid_contract_combinations_are_accepted(overrides):
    assert find_waypoint_problem(make_waypoint(**overrides)) is None


def test_the_only_unsupported_feature_is_profile():
    assert find_unsupported_feature(make_waypoint()) is None
    assert find_unsupported_feature(make_waypoint(arrival_action=ARRIVAL_WAIT, wait_s=1.0)) is None
    assert find_unsupported_feature(make_waypoint(arrival_action=ARRIVAL_MANUAL)) is None  # PR 3 で対応
    assert "profile" in find_unsupported_feature(make_waypoint(profile="narrow"))
    for action in (ARRIVAL_STOP, ARRIVAL_WAIT, ARRIVAL_PAUSE):
        aligned = make_waypoint(arrival_action=action, align_heading=True, heading_rad=1.0)
        assert find_unsupported_feature(aligned) is None  # 向き合わせは controller の turn in place で実行する


def test_alignment_with_a_stopping_action_is_accepted_for_the_whole_goal():
    waypoints = [make_waypoint(arrival_action=ARRIVAL_STOP, align_heading=True, heading_rad=1.0), make_waypoint()]
    assert find_goal_problem(waypoints, start_index=0) is None


def test_goal_problem_names_the_waypoint_index():
    waypoints = [make_waypoint(), make_waypoint(arrival_action=ARRIVAL_PASS, align_heading=True)]
    assert "waypoints[1]" in find_goal_problem(waypoints, start_index=0)
    assert "waypoints[0]" in find_goal_problem([make_waypoint(profile="x")], start_index=0)
    assert find_goal_problem([], start_index=0)
    assert find_goal_problem([make_waypoint()], start_index=1)
    assert find_goal_problem([make_waypoint(), make_waypoint()], start_index=1) is None


def test_pass_at_the_final_waypoint_is_read_as_stop():
    assert effective_arrival_action(ARRIVAL_PASS, is_final=True) == ARRIVAL_STOP
    assert effective_arrival_action(ARRIVAL_PASS, is_final=False) == ARRIVAL_PASS
    for action in (ARRIVAL_STOP, ARRIVAL_WAIT, ARRIVAL_PAUSE):
        assert effective_arrival_action(action, is_final=True) == action
        assert effective_arrival_action(action, is_final=False) == action


def test_only_an_intermediate_pass_without_alignment_keeps_driving():
    assert not is_stopping_arrival(ARRIVAL_PASS, align_heading=False, is_final=False)
    assert is_stopping_arrival(ARRIVAL_PASS, align_heading=False, is_final=True)
    assert is_stopping_arrival(ARRIVAL_STOP, align_heading=False, is_final=False)
    assert is_stopping_arrival(ARRIVAL_WAIT, align_heading=False, is_final=False)
    assert is_stopping_arrival(ARRIVAL_PAUSE, align_heading=False, is_final=False)


def test_has_elapsed_is_inclusive_of_the_duration():
    assert not has_elapsed(10.0, 12.9, 3.0)
    assert has_elapsed(10.0, 13.0, 3.0)
    assert has_elapsed(10.0, 10.0, 0.0)


def test_wait_then_done_returns_to_planning_for_the_next_segment():
    state = next_state(MissionState.FOLLOWING, MissionEvent.WAIT_STARTED)
    assert state is MissionState.WAITING
    assert next_state(state, MissionEvent.ARRIVAL_COMPLETED) is MissionState.PLANNING


def test_stop_arrival_goes_straight_to_replanning():
    assert next_state(MissionState.FOLLOWING, MissionEvent.ARRIVAL_COMPLETED) is MissionState.PLANNING


def test_pause_during_a_wait_is_paused_and_resume_returns_to_the_rest_of_the_wait():
    paused = next_state(MissionState.WAITING, MissionEvent.PAUSE)
    assert paused is MissionState.PAUSED
    assert next_state(paused, MissionEvent.WAIT_RESUMED) is MissionState.WAITING
    assert next_state(paused, MissionEvent.RESUME) is MissionState.PLANNING  # 待機中でなかった pause


def test_wait_resumed_is_ignored_outside_paused():
    for state in (MissionState.IDLE, MissionState.PLANNING, MissionState.FOLLOWING, MissionState.WAITING):
        assert next_state(state, MissionEvent.WAIT_RESUMED) is state


def test_alignment_then_wait_then_done():
    state = next_state(MissionState.FOLLOWING, MissionEvent.ALIGN_STARTED)
    assert state is MissionState.ALIGNING
    state = next_state(state, MissionEvent.WAIT_STARTED)
    assert state is MissionState.WAITING
    assert next_state(state, MissionEvent.ARRIVAL_COMPLETED) is MissionState.PLANNING


def test_alignment_done_goes_to_planning_or_finishes():
    assert next_state(MissionState.ALIGNING, MissionEvent.ARRIVAL_COMPLETED) is MissionState.PLANNING
    assert next_state(MissionState.ALIGNING, MissionEvent.FINAL_REACHED) is MissionState.IDLE


def test_pause_during_alignment_is_paused_and_resume_returns_to_alignment():
    paused = next_state(MissionState.ALIGNING, MissionEvent.PAUSE)
    assert paused is MissionState.PAUSED
    assert next_state(paused, MissionEvent.ALIGN_RESUMED) is MissionState.ALIGNING


def test_alignment_is_left_at_once_by_cancel_abort_and_a_new_goal():
    assert next_state(MissionState.ALIGNING, MissionEvent.CANCEL) is MissionState.IDLE
    assert next_state(MissionState.ALIGNING, MissionEvent.ABORT) is MissionState.IDLE
    assert next_state(MissionState.ALIGNING, MissionEvent.GOAL_ACCEPTED) is MissionState.PLANNING


def test_align_resumed_is_ignored_outside_paused():
    for state in (MissionState.IDLE, MissionState.PLANNING, MissionState.FOLLOWING, MissionState.ALIGNING):
        assert next_state(state, MissionEvent.ALIGN_RESUMED) is state


def test_quaternion_from_yaw_round_trips_through_the_yaw():
    for yaw_rad in (0.0, 1.0, -2.5, math.pi - 0.01, 7.0):
        _x, _y, z, w = quaternion_from_yaw(yaw_rad)
        assert math.atan2(math.sin(yaw_rad), math.cos(yaw_rad)) == pytest.approx(2.0 * math.atan2(z, w))


def test_final_reached_from_a_wait_is_idle():
    assert next_state(MissionState.WAITING, MissionEvent.FINAL_REACHED) is MissionState.IDLE
    assert next_state(MissionState.WAITING, MissionEvent.CANCEL) is MissionState.IDLE
    assert next_state(MissionState.WAITING, MissionEvent.GOAL_ACCEPTED) is MissionState.PLANNING


def test_segment_ends_at_the_first_stopping_waypoint_or_the_final_one():
    passing = make_waypoint()
    stopping = make_waypoint(arrival_action=ARRIVAL_STOP)
    assert segment_end_index([passing, passing, passing], start_index=0) == 2  # 既定は全点を 1 区間
    assert segment_end_index([passing, stopping, passing], start_index=0) == 1
    assert segment_end_index([passing, stopping, passing], start_index=2) == 2
    assert segment_end_index([stopping, passing, stopping], start_index=1) == 2
    assert segment_end_index([passing, make_waypoint(arrival_action=ARRIVAL_WAIT, wait_s=1.0), passing], 0) == 1
    assert segment_end_index([passing, make_waypoint(arrival_action=ARRIVAL_PAUSE), passing], 0) == 1
    aligned = make_waypoint(arrival_action=ARRIVAL_STOP, align_heading=True, heading_rad=0.5)
    assert segment_end_index([passing, aligned, passing], start_index=0) == 1


def test_segment_starting_on_a_stopping_waypoint_ends_there():
    stopping = make_waypoint(arrival_action=ARRIVAL_STOP)
    assert segment_end_index([stopping, make_waypoint()], start_index=0) == 0
