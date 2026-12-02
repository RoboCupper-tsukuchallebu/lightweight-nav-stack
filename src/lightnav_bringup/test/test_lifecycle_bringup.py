"""bring_up_node / bring_up_nodes bring a node to active by its state, whichever state the launch left it in.

No ROS runs here: FakeLifecycleNode is a state machine that answers like the lifecycle services. The failures that are
simulated are the ones seen on the robot (Issue #82): a node left `inactive` because the launch missed the event, a node
whose services are not discovered yet.
"""

import logging

import pytest
from lifecycle_msgs.msg import State, Transition
from lightnav_bringup.lifecycle_bringup import (
    BringUpPolicy,
    NodeBringUpResult,
    bring_up_node,
    bring_up_nodes,
    describe_state,
    exit_code_for,
)

UNCONFIGURED = State.PRIMARY_STATE_UNCONFIGURED
INACTIVE = State.PRIMARY_STATE_INACTIVE
ACTIVE = State.PRIMARY_STATE_ACTIVE
FINALIZED = State.PRIMARY_STATE_FINALIZED
CONFIGURING = State.TRANSITION_STATE_CONFIGURING
POLICY = BringUpPolicy(max_attempts=5, retry_interval_seconds=0.5)


class FakeLifecycleNode:
    """Answers like get_state / change_state. `silent_reads` reads and `rejected_requests` requests fail first."""

    def __init__(self, name, state_id, events, silent_reads=0, rejected_requests=0, shown_states=()):
        self.name = name
        self.state_id = state_id
        self.events = events
        self.silent_reads = silent_reads
        self.rejected_requests = rejected_requests
        self.shown_states = list(shown_states)  # states reported (one per read) before the real one
        self.requested_transition_ids = []

    def read_state_id(self):
        self.events.append((self.name, "read"))
        if self.silent_reads > 0:
            self.silent_reads -= 1
            return None
        if self.shown_states:
            return self.shown_states.pop(0)
        return self.state_id

    def request_transition(self, transition_id):
        self.events.append((self.name, "request", transition_id))
        self.requested_transition_ids.append(transition_id)
        if self.rejected_requests > 0:
            self.rejected_requests -= 1
            return False
        if transition_id == Transition.TRANSITION_CONFIGURE and self.state_id == UNCONFIGURED:
            self.state_id = INACTIVE
            return True
        if transition_id == Transition.TRANSITION_ACTIVATE and self.state_id == INACTIVE:
            self.state_id = ACTIVE
            return True
        return False


class RecordingHandler(logging.Handler):
    """Keeps the formatted messages. pytest's caplog is not used: a ROS pytest plugin can disable its capture."""

    def __init__(self):
        super().__init__()
        self.messages = []

    def emit(self, record):
        self.messages.append(f"{record.levelname}: {record.getMessage()}")


class SleepRecorder:
    def __init__(self):
        self.durations = []

    def __call__(self, seconds):
        self.durations.append(seconds)


def make_node(state_id, **kwargs):
    return FakeLifecycleNode("node_a", state_id, events=[], **kwargs)


def test_node_left_inactive_is_activated():
    # Arrange: the state seen on the robot, configured by the launch but never activated.
    node = make_node(INACTIVE)

    # Act
    result = bring_up_node("node_a", node, POLICY, logging.getLogger("t"), SleepRecorder())

    # Assert
    assert result == NodeBringUpResult("node_a", True, 2, "active")
    assert node.requested_transition_ids == [Transition.TRANSITION_ACTIVATE]


def test_unconfigured_node_is_configured_and_then_activated():
    node = make_node(UNCONFIGURED)

    result = bring_up_node("node_a", node, POLICY, logging.getLogger("t"), SleepRecorder())

    assert result.is_active
    assert node.requested_transition_ids == [Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE]


def test_active_node_gets_no_request():
    node = make_node(ACTIVE)

    result = bring_up_node("node_a", node, POLICY, logging.getLogger("t"), SleepRecorder())

    assert result.is_active
    assert node.requested_transition_ids == []


def test_progress_does_not_sleep():
    sleep = SleepRecorder()

    bring_up_node("node_a", make_node(UNCONFIGURED), POLICY, logging.getLogger("t"), sleep)

    assert sleep.durations == []


def test_waits_until_get_state_answers():
    node = make_node(INACTIVE, silent_reads=3)
    sleep = SleepRecorder()

    result = bring_up_node("node_a", node, POLICY, logging.getLogger("t"), sleep)

    assert result.is_active
    assert sleep.durations == [POLICY.retry_interval_seconds] * 3


def test_retries_a_request_that_was_not_accepted():
    node = make_node(UNCONFIGURED, rejected_requests=1)
    sleep = SleepRecorder()

    result = bring_up_node("node_a", node, POLICY, logging.getLogger("t"), sleep)

    assert result.is_active
    assert node.requested_transition_ids == [
        Transition.TRANSITION_CONFIGURE,
        Transition.TRANSITION_CONFIGURE,
        Transition.TRANSITION_ACTIVATE,
    ]
    assert sleep.durations == [POLICY.retry_interval_seconds]


def test_transitional_state_sends_nothing_and_waits():
    node = make_node(INACTIVE, shown_states=[CONFIGURING, CONFIGURING])
    sleep = SleepRecorder()

    result = bring_up_node("node_a", node, POLICY, logging.getLogger("t"), sleep)

    assert result.is_active
    assert node.requested_transition_ids == [Transition.TRANSITION_ACTIVATE]
    assert len(sleep.durations) == 2


def test_gives_up_after_max_attempts_and_names_the_node_in_the_error():
    node = make_node(UNCONFIGURED, silent_reads=100)
    sleep = SleepRecorder()
    handler = RecordingHandler()
    logger = logging.getLogger("test_gives_up")
    logger.addHandler(handler)

    try:
        result = bring_up_node("node_a", node, POLICY, logger, sleep)
    finally:
        logger.removeHandler(handler)

    assert not result.is_active
    assert result.attempts_used == POLICY.max_attempts
    assert result.detail == "no answer from get_state"
    assert len(sleep.durations) == POLICY.max_attempts - 1  # no sleep after the last attempt
    assert "ERROR: node_a: not active after 5 attempts, last: no answer from get_state" in handler.messages


def test_accepted_transition_on_the_last_attempt_is_read_back():
    policy = BringUpPolicy(max_attempts=2, retry_interval_seconds=0.5)
    node = make_node(UNCONFIGURED)

    result = bring_up_node("node_a", node, policy, logging.getLogger("t"), SleepRecorder())

    # attempt 1 configures, attempt 2 activates; only the read after the loop shows `active`.
    assert result.is_active


def test_finalized_node_fails_at_once_without_a_request():
    node = make_node(FINALIZED)
    sleep = SleepRecorder()

    result = bring_up_node("node_a", node, POLICY, logging.getLogger("t"), sleep)

    assert result == NodeBringUpResult("node_a", False, 1, "finalized")
    assert node.requested_transition_ids == []
    assert sleep.durations == []


def test_nodes_are_brought_up_in_the_given_order_and_a_failure_does_not_stop_the_rest():
    events = []
    drivers = {
        "monitor": FakeLifecycleNode("monitor", INACTIVE, events),
        "planner": FakeLifecycleNode("planner", FINALIZED, events),
        "safety_gate": FakeLifecycleNode("safety_gate", UNCONFIGURED, events),
    }

    results = bring_up_nodes(drivers, POLICY, logging.getLogger("t"), SleepRecorder())

    assert [result.node_name for result in results] == ["monitor", "planner", "safety_gate"]
    assert [result.is_active for result in results] == [True, False, True]
    node_names_in_event_order = list(dict.fromkeys(event[0] for event in events))
    assert node_names_in_event_order == ["monitor", "planner", "safety_gate"]
    # Not interleaved: the gate is touched only after the node before it is finished.
    last_planner_index = max(index for index, event in enumerate(events) if event[0] == "planner")
    first_gate_index = min(index for index, event in enumerate(events) if event[0] == "safety_gate")
    assert last_planner_index < first_gate_index


def test_exit_code_is_zero_only_when_every_node_is_active():
    active = NodeBringUpResult("a", True, 1, "active")
    failed = NodeBringUpResult("b", False, 5, "inactive")

    assert exit_code_for((active, active)) == 0
    assert exit_code_for((active, failed)) == 1


@pytest.mark.parametrize(
    "max_attempts, retry_interval_seconds",
    [(0, 1.0), (-1, 1.0), (3, 0.0), (3, -0.5)],
)
def test_policy_rejects_values_that_cannot_work(max_attempts, retry_interval_seconds):
    with pytest.raises(ValueError):
        BringUpPolicy(max_attempts=max_attempts, retry_interval_seconds=retry_interval_seconds)


def test_describe_state_names_known_states_and_none():
    assert describe_state(INACTIVE) == "inactive"
    assert describe_state(None) == "no answer from get_state"
    assert describe_state(99) == "unknown state 99"
