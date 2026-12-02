"""Node that configures and activates the lifecycle nodes listed in `node_names`, in that order, then exits.

Parameters:
  node_names                (string array, required) Node names in the order to bring them up. Nodes are in the root namespace.
  max_attempts              (int, default 15)        Attempts per node (read the state, send at most one transition).
  retry_interval_seconds    (double, default 1.0)    Sleep after an attempt that made no progress.
  service_timeout_seconds   (double, default 1.0)    Wait for a service to appear and for its answer, per call.

Exit code: 0 when every node is active, 1 when a node is not active after its attempts (ERROR log names the node
and its last state), 2 when the parameters are invalid. The nodes themselves keep running whatever the exit code is.
"""

import sys

import rclpy
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

from lightnav_bringup.lifecycle_bringup import (
    BringUpPolicy,
    bring_up_nodes,
    exit_code_for,
)

DEFAULT_MAX_ATTEMPTS = 15
DEFAULT_RETRY_INTERVAL_SECONDS = 1.0
DEFAULT_SERVICE_TIMEOUT_SECONDS = 1.0
INVALID_PARAMETERS_EXIT_CODE = 2
INTERRUPTED_EXIT_CODE = 130


class RclpyLifecycleNodeDriver:
    """`get_state` / `change_state` of one node. The clients are created once, so discovery is paid once per node."""

    def __init__(self, supervisor_node: Node, node_name: str, service_timeout_seconds: float):
        self.supervisor_node = supervisor_node
        self.service_timeout_seconds = service_timeout_seconds
        self.get_state_client = supervisor_node.create_client(GetState, f"/{node_name}/get_state")
        self.change_state_client = supervisor_node.create_client(ChangeState, f"/{node_name}/change_state")

    def call(self, client, request):
        """The response, or None when the service is absent or does not answer within the timeout."""
        if not client.wait_for_service(timeout_sec=self.service_timeout_seconds):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.supervisor_node, future, timeout_sec=self.service_timeout_seconds)
        if not future.done():
            # A late answer must not reach a request nobody waits for.
            client.remove_pending_request(future)
            return None
        return future.result()

    def read_state_id(self) -> int | None:
        response = self.call(self.get_state_client, GetState.Request())
        return None if response is None else response.current_state.id

    def request_transition(self, transition_id: int) -> bool:
        request = ChangeState.Request()
        request.transition.id = transition_id
        response = self.call(self.change_state_client, request)
        return response is not None and response.success

    def destroy(self):
        self.supervisor_node.destroy_client(self.get_state_client)
        self.supervisor_node.destroy_client(self.change_state_client)


def read_policy_and_names(supervisor_node: Node):
    supervisor_node.declare_parameter("node_names", rclpy.Parameter.Type.STRING_ARRAY)
    supervisor_node.declare_parameter("max_attempts", DEFAULT_MAX_ATTEMPTS)
    supervisor_node.declare_parameter("retry_interval_seconds", DEFAULT_RETRY_INTERVAL_SECONDS)
    supervisor_node.declare_parameter("service_timeout_seconds", DEFAULT_SERVICE_TIMEOUT_SECONDS)
    node_names = tuple(supervisor_node.get_parameter("node_names").value or ())
    if not node_names:
        raise ValueError("node_names must list at least one node")
    if len(set(node_names)) != len(node_names):
        raise ValueError(f"node_names has a duplicate: {node_names}")
    service_timeout_seconds = supervisor_node.get_parameter("service_timeout_seconds").value
    if service_timeout_seconds <= 0.0:
        raise ValueError(f"service_timeout_seconds must be positive, got {service_timeout_seconds}")
    policy = BringUpPolicy(
        max_attempts=supervisor_node.get_parameter("max_attempts").value,
        retry_interval_seconds=supervisor_node.get_parameter("retry_interval_seconds").value,
    )
    return node_names, policy, service_timeout_seconds


def run_supervisor(supervisor_node: Node) -> int:
    try:
        node_names, policy, service_timeout_seconds = read_policy_and_names(supervisor_node)
    except (ValueError, rclpy.exceptions.ParameterException) as error:
        supervisor_node.get_logger().error(f"invalid parameters: {error}")
        return INVALID_PARAMETERS_EXIT_CODE

    drivers = {
        node_name: RclpyLifecycleNodeDriver(supervisor_node, node_name, service_timeout_seconds)
        for node_name in node_names
    }
    try:
        results = bring_up_nodes(drivers, policy, supervisor_node.get_logger())
    finally:
        for driver in drivers.values():
            driver.destroy()
    failed_names = [result.node_name for result in results if not result.is_active]
    if failed_names:
        supervisor_node.get_logger().error(f"nodes not active: {', '.join(failed_names)}")
    else:
        supervisor_node.get_logger().info(f"all {len(results)} nodes are active")
    return exit_code_for(results)


def main(args=None) -> int:
    rclpy.init(args=args)
    supervisor_node = Node("lightnav_lifecycle_supervisor")
    try:
        return run_supervisor(supervisor_node)
    except KeyboardInterrupt:
        return INTERRUPTED_EXIT_CODE
    finally:
        supervisor_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
