"""lifecycle_supervisor against real rclpy lifecycle nodes in this process (Issue #82).

The regression case is a node that something else already configured and that nobody activated: the state the robot
was left in when the launch missed the `transition_event` message. The supervisor must find it by `get_state`.
The node names are not the ones of the robot, so a test never touches a real node (ROS_DOMAIN_ID is 44 here, see CLAUDE.md).
"""

import logging
import threading
import time

import pytest
import rclpy
from lifecycle_msgs.msg import State, Transition
from lightnav_bringup.lifecycle_bringup import (
    BringUpPolicy,
    bring_up_nodes,
    exit_code_for,
)
from lightnav_bringup.lifecycle_supervisor import (
    INVALID_PARAMETERS_EXIT_CODE,
    RclpyLifecycleNodeDriver,
    run_supervisor,
)
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter

FIRST_NODE_NAME = "lightnav_test_lifecycle_first"
SECOND_NODE_NAME = "lightnav_test_lifecycle_second"
FAST_POLICY = BringUpPolicy(max_attempts=40, retry_interval_seconds=0.1)
SERVICE_TIMEOUT_SECONDS = 0.5
LATE_START_DELAY_SECONDS = 1.0
CONFIGURE_WAIT_SECONDS = 20.0
STAY_INACTIVE_OBSERVATION_SECONDS = 3.0


class ConfigurableLifecycleNode(LifecycleNode):
    def __init__(self, node_name, does_configure_succeed=True):
        super().__init__(node_name)
        self.does_configure_succeed = does_configure_succeed

    def on_configure(self, state):
        return TransitionCallbackReturn.SUCCESS if self.does_configure_succeed else TransitionCallbackReturn.FAILURE


class BackgroundNodes:
    """Spins lifecycle nodes in a thread, so the main thread is free to run the supervisor."""

    def __init__(self):
        self.executor = MultiThreadedExecutor()
        self.nodes = []
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)

    def start(self):
        self.thread.start()

    def add(self, node):
        self.nodes.append(node)
        self.executor.add_node(node)

    def stop(self):
        self.executor.shutdown()
        self.thread.join(timeout=5.0)
        for node in self.nodes:
            node.destroy_node()


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def background_nodes():
    nodes = BackgroundNodes()
    nodes.start()
    yield nodes
    nodes.stop()


@pytest.fixture
def supervisor_node():
    node = Node("lightnav_test_lifecycle_supervisor")
    yield node
    node.destroy_node()


def make_driver(supervisor_node, node_name):
    return RclpyLifecycleNodeDriver(supervisor_node, node_name, SERVICE_TIMEOUT_SECONDS)


def configure_from_outside(driver):
    """What a launch does with its own ChangeState client; the node is then `inactive` and nobody activates it."""
    deadline = time.monotonic() + CONFIGURE_WAIT_SECONDS
    while time.monotonic() < deadline:
        if driver.request_transition(Transition.TRANSITION_CONFIGURE):
            return
    raise AssertionError("could not configure the node from outside")


def test_node_left_inactive_is_activated(background_nodes, supervisor_node):
    # Arrange: configured by someone else, then nobody activated it (the failure of Issue #82).
    node = ConfigurableLifecycleNode(FIRST_NODE_NAME)
    background_nodes.add(node)
    driver = make_driver(supervisor_node, FIRST_NODE_NAME)
    configure_from_outside(driver)
    assert driver.read_state_id() == State.PRIMARY_STATE_INACTIVE

    # Act
    results = bring_up_nodes({FIRST_NODE_NAME: driver}, FAST_POLICY, logging.getLogger("test_supervisor"))

    # Assert
    assert exit_code_for(results) == 0
    assert driver.read_state_id() == State.PRIMARY_STATE_ACTIVE


def test_node_deactivated_after_the_supervisor_finished_stays_inactive(background_nodes, supervisor_node):
    # The stop procedure of the robot (`ros2 lifecycle set /safety_gate_node deactivate`) must not be undone: the
    # supervisor runs once and does not watch. The old OnStateTransition handler activated again on every `inactive`.
    background_nodes.add(ConfigurableLifecycleNode(FIRST_NODE_NAME))
    driver = make_driver(supervisor_node, FIRST_NODE_NAME)
    results = bring_up_nodes({FIRST_NODE_NAME: driver}, FAST_POLICY, logging.getLogger("test_supervisor"))
    assert exit_code_for(results) == 0

    assert driver.request_transition(Transition.TRANSITION_DEACTIVATE)
    time.sleep(STAY_INACTIVE_OBSERVATION_SECONDS)

    assert driver.read_state_id() == State.PRIMARY_STATE_INACTIVE


def test_unconfigured_nodes_become_active(background_nodes, supervisor_node):
    background_nodes.add(ConfigurableLifecycleNode(FIRST_NODE_NAME))
    background_nodes.add(ConfigurableLifecycleNode(SECOND_NODE_NAME))
    drivers = {name: make_driver(supervisor_node, name) for name in (FIRST_NODE_NAME, SECOND_NODE_NAME)}

    results = bring_up_nodes(drivers, FAST_POLICY, logging.getLogger("test_supervisor"))

    assert exit_code_for(results) == 0
    assert [drivers[name].read_state_id() for name in drivers] == [State.PRIMARY_STATE_ACTIVE] * 2


def test_node_that_starts_after_the_supervisor_is_waited_for(background_nodes, supervisor_node):
    def start_late():
        time.sleep(LATE_START_DELAY_SECONDS)
        background_nodes.add(ConfigurableLifecycleNode(FIRST_NODE_NAME))

    late_starter = threading.Thread(target=start_late)
    late_starter.start()
    driver = make_driver(supervisor_node, FIRST_NODE_NAME)

    try:
        results = bring_up_nodes({FIRST_NODE_NAME: driver}, FAST_POLICY, logging.getLogger("test_supervisor"))
    finally:
        late_starter.join()

    assert exit_code_for(results) == 0
    assert results[0].attempts_used > 1  # the first attempts found no service


def test_node_that_fails_to_configure_is_reported_and_the_next_one_is_still_activated(
    background_nodes, supervisor_node
):
    background_nodes.add(ConfigurableLifecycleNode(FIRST_NODE_NAME, does_configure_succeed=False))
    background_nodes.add(ConfigurableLifecycleNode(SECOND_NODE_NAME))
    drivers = {name: make_driver(supervisor_node, name) for name in (FIRST_NODE_NAME, SECOND_NODE_NAME)}
    policy = BringUpPolicy(max_attempts=3, retry_interval_seconds=0.05)

    results = bring_up_nodes(drivers, policy, logging.getLogger("test_supervisor"))

    assert [result.is_active for result in results] == [False, True]
    assert results[0].detail == "configure was not accepted"
    assert exit_code_for(results) == 1


def make_supervisor_node(**overrides):
    # An empty list is typed explicitly: rclpy would infer BYTE_ARRAY from [] and reject it.
    parameters = [
        Parameter(name, Parameter.Type.STRING_ARRAY, value) if name == "node_names" else Parameter(name, value=value)
        for name, value in overrides.items()
    ]
    return Node("lightnav_test_lifecycle_supervisor", parameter_overrides=parameters)


def test_run_supervisor_returns_zero_when_all_nodes_become_active(background_nodes):
    background_nodes.add(ConfigurableLifecycleNode(FIRST_NODE_NAME))
    supervisor_node = make_supervisor_node(
        node_names=[FIRST_NODE_NAME],
        max_attempts=40,
        retry_interval_seconds=0.1,
        service_timeout_seconds=SERVICE_TIMEOUT_SECONDS,
    )
    try:
        assert run_supervisor(supervisor_node) == 0
    finally:
        supervisor_node.destroy_node()


def test_run_supervisor_returns_one_when_a_node_never_appears():
    supervisor_node = make_supervisor_node(
        node_names=["lightnav_test_lifecycle_missing"],
        max_attempts=2,
        retry_interval_seconds=0.05,
        service_timeout_seconds=0.2,
    )
    try:
        assert run_supervisor(supervisor_node) == 1
    finally:
        supervisor_node.destroy_node()


@pytest.mark.parametrize(
    "overrides",
    [
        {},
        {"node_names": []},
        {"node_names": [FIRST_NODE_NAME, FIRST_NODE_NAME]},
        {"node_names": [FIRST_NODE_NAME], "max_attempts": 0},
        {"node_names": [FIRST_NODE_NAME], "retry_interval_seconds": 0.0},
        {"node_names": [FIRST_NODE_NAME], "service_timeout_seconds": -1.0},
    ],
)
def test_run_supervisor_rejects_invalid_parameters(overrides):
    supervisor_node = make_supervisor_node(**overrides)
    try:
        assert run_supervisor(supervisor_node) == INVALID_PARAMETERS_EXIT_CODE
    finally:
        supervisor_node.destroy_node()
