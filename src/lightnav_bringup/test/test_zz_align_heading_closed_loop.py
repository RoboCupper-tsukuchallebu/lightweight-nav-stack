"""mission_node と本物の controller_node を閉ループで繋ぎ、向き合わせ（align_heading, Issue #108）を確かめる。

mission は同じプロセスで動かし、controller_node は別プロセスで動かす（lifecycle は ChangeState で active にする）。
試験が受け持つのは、PlanPath（直線の経路を返す fake）、/lightnav/cmd_vel_raw を積分して /lightnav/pose を出す一輪車モデル、
ObstacleStatus（stop zone の占有を試験が切り替える）。safety_gate・pose_adapter・obstacle_monitor・local_grid は輪に入れない
（safety_gate の rate 制限と上限は効かない。controller の出力をそのまま積分する）。

ファイル名が test_zz_ なのは、pytest が名前順に走らせるので、launch_testing の試験（test_robot_launch_*）の後に回すため。
同じプロセスで mission_node を動かしたあとだと、あとの launch の試験で lightnav_mission が active にならなかった（原因は未調査）。
"""

import contextlib
import itertools
import math
import os
import subprocess
import threading
import time
import warnings
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from lightnav_mission.mission_node import MissionNode
from nav_msgs.msg import Path as PathMessage
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from lightnav_msgs.action import FollowWaypoints
from lightnav_msgs.msg import FollowStatus, ObstacleStatus, VelocityCommand, Waypoint
from lightnav_msgs.srv import PlanPath

MODEL_PERIOD_S = 0.05
INPUT_TIMEOUT_S = 3.0
MAX_STEP_S = 0.2  # 実行が遅れても、一度に進める時間はこれまで
WAIT_TIMEOUT_S = 20.0
HEADING_RAD = 1.0  # controller の rotate_in_place_heading_threshold_rad（1.2 rad）より小さい向きのずれ（以前は前進してしまった）
HEADING_TOLERANCE_RAD = 0.1
MAX_ANGULAR_RPS = 0.4  # controller の既定の w_max
CONTROLLER_EXIT_TIMEOUT_S = 10.0


def wait_until(predicate, timeout_s=WAIT_TIMEOUT_S):
    deadline_s = time.monotonic() + timeout_s
    while time.monotonic() < deadline_s:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def wrap_angle_rad(angle_rad):
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def stop_controller_process(controller):
    controller.terminate()
    try:
        controller.wait(timeout=CONTROLLER_EXIT_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        controller.kill()
        controller.wait()
        warnings.warn(
            "controller_node did not exit after SIGTERM; killed and reaped the test process",
            RuntimeWarning,
            stacklevel=2,
        )


class Plant(Node):
    """fake の planner・一輪車モデル・ObstacleStatus。"""

    def __init__(self):
        super().__init__("align_closed_loop_plant")
        group = ReentrantCallbackGroup()
        self.x_m, self.y_m, self.yaw_rad = 0.0, 0.0, 0.0
        self.is_stop_zone_occupied = False
        self.commanded = VelocityCommand()
        self.max_angular_seen_rps = 0.0
        self.feedback_states = []
        self.follow_status = None
        self.create_service(PlanPath, "/lightnav/planner/plan_path", self._plan, callback_group=group)
        self.create_subscription(
            VelocityCommand, "/lightnav/cmd_vel_raw", self._on_command, 10, callback_group=group)
        self.create_subscription(
            FollowStatus, "/lightnav/follow_status", self._on_status, 10, callback_group=group)
        self.pose_publisher = self.create_publisher(PoseStamped, "/lightnav/pose", 10)
        self.obstacle_publisher = self.create_publisher(ObstacleStatus, "/lightnav/obstacle_status", 10)
        self._last_step_s = time.monotonic()
        self.create_timer(MODEL_PERIOD_S, self._step, callback_group=group)
        self.action_client = ActionClient(
            self, FollowWaypoints, "/lightnav/mission/follow_waypoints", callback_group=group)
        self.pause_client = self.create_client(Trigger, "/lightnav/mission/pause", callback_group=group)
        self.change_state_client = self.create_client(
            ChangeState, "/controller_node/change_state", callback_group=group)

    def _on_command(self, message):
        self.commanded = message
        self.max_angular_seen_rps = max(self.max_angular_seen_rps, abs(message.twist.angular.z))

    def _on_status(self, message):
        self.follow_status = message

    def _plan(self, request, response):
        response.success = True
        response.path = PathMessage()
        start = request.start.pose.position
        points = [(start.x, start.y)] + [(waypoint.x, waypoint.y) for waypoint in request.waypoints]
        indices = []
        for (from_x, from_y), (to_x, to_y) in itertools.pairwise(points):
            steps = max(1, int(math.hypot(to_x - from_x, to_y - from_y) / 0.1))
            for step in range(steps):
                pose = PoseStamped()
                pose.pose.position.x = from_x + (to_x - from_x) * step / steps
                pose.pose.position.y = from_y + (to_y - from_y) * step / steps
                pose.pose.orientation.w = 1.0
                response.path.poses.append(pose)
            indices.append(len(response.path.poses))
        last = PoseStamped()
        last.pose.position.x, last.pose.position.y = points[-1]
        last.pose.orientation.w = 1.0
        response.path.poses.append(last)
        response.waypoint_indices = indices
        return response

    def _step(self):
        now_s = time.monotonic()
        step_s = min(now_s - self._last_step_s, MAX_STEP_S)  # 実時間で積分する（遅れても動きの速さは変わらない）
        self._last_step_s = now_s
        command = self.commanded
        velocity, angular = (0.0, 0.0) if command.is_hard_stop else (
            command.twist.linear.x, command.twist.angular.z)
        self.yaw_rad = wrap_angle_rad(self.yaw_rad + angular * step_s)
        self.x_m += velocity * math.cos(self.yaw_rad) * step_s
        self.y_m += velocity * math.sin(self.yaw_rad) * step_s
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = self.x_m, self.y_m
        pose.pose.orientation.z = math.sin(self.yaw_rad / 2.0)
        pose.pose.orientation.w = math.cos(self.yaw_rad / 2.0)
        self.pose_publisher.publish(pose)
        status = ObstacleStatus()
        status.header.stamp = pose.header.stamp
        status.is_stop_zone_occupied = self.is_stop_zone_occupied
        self.obstacle_publisher.publish(status)

    def send_goal(self, waypoints):
        goal = FollowWaypoints.Goal()
        goal.waypoints = waypoints

        def record_feedback(message):
            self.feedback_states.append(message.feedback.state)

        future = self.action_client.send_goal_async(goal, feedback_callback=record_feedback)
        assert wait_until(future.done)
        return future.result()

    def change_controller_state(self, transition_id):
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self.change_state_client.call_async(request)
        assert wait_until(future.done)
        assert future.result().success


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    """このファイルの試験だけが rclpy を初期化し、終わったら戻す（同じ pytest の launch_testing の試験は自分で init する）。"""
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def loop():
    controller_path = Path(get_package_prefix("lightnav_controller")) / "lib" / "lightnav_controller" / "controller_node"
    controller = subprocess.Popen(
        [str(controller_path), "--ros-args", "-p", "max_path_deviation_m:=2.5",
         # 試験のハーネスは Python で、負荷の高い CI では姿勢・ObstacleStatus の出版が 0.5 s より遅れることがある
         "-p", f"pose_timeout_s:={INPUT_TIMEOUT_S}", "-p", f"obstacle_status_timeout_s:={INPUT_TIMEOUT_S}"],
        env=os.environ.copy(), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    mission = MissionNode(parameter_overrides=[
        rclpy.parameter.Parameter("tick_hz", value=20.0)])
    plant = Plant()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(mission)
    executor.add_node(plant)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        assert wait_until(plant.change_state_client.service_is_ready), "controller_node が起動しない"
        plant.change_controller_state(Transition.TRANSITION_CONFIGURE)
        plant.change_controller_state(Transition.TRANSITION_ACTIVATE)
        mission.trigger_configure()
        mission.trigger_activate()
        assert plant.action_client.wait_for_server(timeout_sec=10.0)
        yield mission, plant
    finally:
        with contextlib.suppress(Exception):  # 後片付けなので失敗は無視する
            mission.trigger_deactivate()
        # Keep the DDS peers alive until the controller has stopped.
        stop_controller_process(controller)
        executor.shutdown()
        thread.join(timeout=2.0)
        mission.destroy_node()
        plant.destroy_node()


def describe(mission, plant):
    """失敗したときに、閉ループのどこで止まったかが分かる状態の一覧。"""
    status = plant.follow_status
    return (
        f"mission={mission._state.value} x={plant.x_m:.2f} y={plant.y_m:.2f} yaw={plant.yaw_rad:.2f} "
        f"follow_state={status.state if status else None} path_id={status.path_id if status else None} "
        f"command=({plant.commanded.twist.linear.x:.2f}, {plant.commanded.twist.angular.z:.2f}, "
        f"hard_stop={plant.commanded.is_hard_stop})")


def aligned_goal():
    first = Waypoint(
        x=2.0, y=0.0, arrival_action=Waypoint.ARRIVAL_STOP, align_heading=True, heading_rad=HEADING_RAD)
    return [first, Waypoint(x=3.0, y=0.0)]


def test_arrives_turns_in_place_to_the_heading_then_goes_on_without_a_timeout(loop):
    mission, plant = loop
    goal_handle = plant.send_goal(aligned_goal())
    assert goal_handle.accepted
    assert wait_until(lambda: mission._state.value == "ALIGNING"), describe(mission, plant)
    start_x, start_y = plant.x_m, plant.y_m
    plant.max_angular_seen_rps = 0.0
    max_translation_m = 0.0
    while mission._state.value == "ALIGNING":
        max_translation_m = max(max_translation_m, math.hypot(plant.x_m - start_x, plant.y_m - start_y))
        time.sleep(0.02)
    assert max_translation_m < 0.02  # 回っている間は前に出ない
    assert plant.max_angular_seen_rps <= MAX_ANGULAR_RPS + 1e-9  # w_max で切れている
    assert abs(wrap_angle_rad(HEADING_RAD - plant.yaw_rad)) <= HEADING_TOLERANCE_RAD + 0.05  # 許容内で止まった
    assert wait_until(lambda: mission._state.value in ("FOLLOWING", "PLANNING", "IDLE"))
    result_future = goal_handle.get_result_async()
    assert wait_until(result_future.done)
    result = result_future.result().result
    assert result.success and result.reached_count == 2
    assert "ALIGNING" in plant.feedback_states


def test_a_blocked_turn_waits_in_aligning_and_resumes_when_the_zone_clears(loop):
    mission, plant = loop
    goal_handle = plant.send_goal(aligned_goal())
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    plant.is_stop_zone_occupied = True  # 着いてから障害物が来る（先に置くと、着く前に走行が止まる）
    time.sleep(0.3)  # 占有が controller に届いて指令が 0 に落ちるのを待つ
    yaw_when_blocked = plant.yaw_rad
    time.sleep(2.0)
    assert mission._state.value == "ALIGNING"  # 勝手に次へ進まず、時間切れにもしない
    assert abs(wrap_angle_rad(plant.yaw_rad - yaw_when_blocked)) < 0.02  # 回っていない
    assert plant.follow_status is not None and plant.follow_status.state == FollowStatus.BLOCKED
    assert not goal_handle.get_result_async().done()
    plant.is_stop_zone_occupied = False
    result_future = goal_handle.get_result_async()
    assert wait_until(result_future.done)
    assert result_future.result().result.success


def test_pause_stops_the_turn_at_once(loop):
    mission, plant = loop
    plant.send_goal(aligned_goal())
    assert wait_until(lambda: mission._state.value == "ALIGNING")
    assert wait_until(lambda: abs(plant.yaw_rad) > 0.1)  # 回り始めている
    future = plant.pause_client.call_async(Trigger.Request())
    assert wait_until(future.done)
    assert wait_until(lambda: mission._state.value == "PAUSED")
    time.sleep(0.3)  # 指令が 0 に落ちるのを待つ
    yaw_after_pause = plant.yaw_rad
    time.sleep(0.5)
    assert plant.yaw_rad == pytest.approx(yaw_after_pause, abs=1e-6)
