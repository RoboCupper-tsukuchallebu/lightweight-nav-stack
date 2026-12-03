"""Drive lifecycle nodes to `active` by reading their state, not by waiting for transition events.

launch_ros announces a transition with a message on `<node>/transition_event` (QoS: reliable, volatile, depth 10).
A volatile topic is not replayed to a subscription that matched after the message was published, so a launch that
reacts to that message (`OnStateTransition`) can miss the "inactive" event and leave the node configured but never
activated (Issue #82). This module never listens for events: each attempt reads the state with `get_state` and sends
the one transition that the state needs, so a lost or late message cannot stall it.

This module does not use ROS itself: the rclpy side is `lifecycle_supervisor.py`, which gives `bring_up_nodes` its drivers.
"""

import logging
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Protocol

from lifecycle_msgs.msg import State, Transition

STATE_LABELS = {
    State.PRIMARY_STATE_UNCONFIGURED: "unconfigured",
    State.PRIMARY_STATE_INACTIVE: "inactive",
    State.PRIMARY_STATE_ACTIVE: "active",
    State.PRIMARY_STATE_FINALIZED: "finalized",
    State.TRANSITION_STATE_CONFIGURING: "configuring",
    State.TRANSITION_STATE_CLEANINGUP: "cleaning up",
    State.TRANSITION_STATE_SHUTTINGDOWN: "shutting down",
    State.TRANSITION_STATE_ACTIVATING: "activating",
    State.TRANSITION_STATE_DEACTIVATING: "deactivating",
    State.TRANSITION_STATE_ERRORPROCESSING: "error processing",
}


class LifecycleNodeDriver(Protocol):
    """What `bring_up_node` needs from one lifecycle node (the rclpy implementation is in lifecycle_supervisor.py)."""

    def read_state_id(self) -> int | None:
        """The primary or transition state id of the node, or None when `get_state` does not answer in time."""

    def request_transition(self, transition_id: int) -> bool:
        """True when `change_state` answered in time and accepted the transition."""


@dataclass(frozen=True)
class BringUpPolicy:
    """Bounds of the retry loop of one node. One attempt reads the state and sends at most one transition."""

    max_attempts: int
    retry_interval_seconds: float

    def __post_init__(self):
        if self.max_attempts < 1:
            raise ValueError(f"max_attempts must be at least 1, got {self.max_attempts}")
        if self.retry_interval_seconds <= 0.0:
            raise ValueError(f"retry_interval_seconds must be positive, got {self.retry_interval_seconds}")


@dataclass(frozen=True)
class NodeBringUpResult:
    node_name: str
    is_active: bool
    attempts_used: int
    detail: str


def describe_state(state_id: int | None) -> str:
    if state_id is None:
        return "no answer from get_state"
    return STATE_LABELS.get(state_id, f"unknown state {state_id}")


def request_next_transition(driver: LifecycleNodeDriver, state_id: int | None) -> tuple[bool, str]:
    """Send the transition that `state_id` needs. Returns (was_accepted, what happened when it was not).

    Nothing is sent when the state is unknown (the node is not ready) or a transition is already running: a request
    then would be rejected or would race with the running one.
    """
    if state_id == State.PRIMARY_STATE_UNCONFIGURED:
        return driver.request_transition(Transition.TRANSITION_CONFIGURE), "configure was not accepted"
    if state_id == State.PRIMARY_STATE_INACTIVE:
        return driver.request_transition(Transition.TRANSITION_ACTIVATE), "activate was not accepted"
    return False, describe_state(state_id)


def bring_up_node(
    node_name: str,
    driver: LifecycleNodeDriver,
    policy: BringUpPolicy,
    logger: logging.Logger,
    sleep: Callable[[float], None] = time.sleep,
) -> NodeBringUpResult:
    """Configure and activate one node, whatever state it is found in. Sleeps only after an attempt that made no progress."""
    last_detail = "no attempt was made"
    for attempt in range(1, policy.max_attempts + 1):
        state_id = driver.read_state_id()
        if state_id == State.PRIMARY_STATE_ACTIVE:
            return NodeBringUpResult(node_name, True, attempt, "active")
        if state_id == State.PRIMARY_STATE_FINALIZED:
            logger.error(f"{node_name}: finalized, it cannot be activated again")
            return NodeBringUpResult(node_name, False, attempt, "finalized")

        was_accepted, last_detail = request_next_transition(driver, state_id)
        if was_accepted:
            logger.info(f"{node_name}: was {describe_state(state_id)}, transition accepted (attempt {attempt})")
            continue
        logger.warning(f"{node_name}: {last_detail} (attempt {attempt}/{policy.max_attempts})")
        if attempt < policy.max_attempts:
            sleep(policy.retry_interval_seconds)

    # The last attempt may have been an accepted transition that nobody has read back yet.
    if driver.read_state_id() == State.PRIMARY_STATE_ACTIVE:
        return NodeBringUpResult(node_name, True, policy.max_attempts, "active")
    logger.error(f"{node_name}: not active after {policy.max_attempts} attempts, last: {last_detail}")
    return NodeBringUpResult(node_name, False, policy.max_attempts, last_detail)


def bring_up_nodes(
    drivers: Mapping[str, LifecycleNodeDriver],
    policy: BringUpPolicy,
    logger: logging.Logger,
    sleep: Callable[[float], None] = time.sleep,
) -> tuple[NodeBringUpResult, ...]:
    """Bring the nodes up one after another in the order of `drivers`. A failed node does not stop the others."""
    return tuple(bring_up_node(node_name, driver, policy, logger, sleep) for node_name, driver in drivers.items())


def exit_code_for(results: tuple[NodeBringUpResult, ...]) -> int:
    return 0 if all(result.is_active for result in results) else 1
