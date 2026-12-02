"""gamepad_waypoints ノードを fake の /joy・姿勢・自己位置の状態で動かす単体試験。"""

import contextlib
import math
import threading
import time

import pytest
import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from lightnav_mission.gamepad_waypoints import DIAGNOSTIC_NAME, GamepadWaypointsNode
from lightnav_mission.gamepad_waypoints_logic import GamepadConfigurationError
from nav_msgs.msg import Path
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy

from lightnav_msgs.msg import LocalizationStatus

WAIT_TIMEOUT_S = 5.0
REGISTER_BUTTON = 5
UNDO_BUTTON = 4
BUTTON_COUNT = 11
LATCHED_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def wait_until(predicate, timeout_s=WAIT_TIMEOUT_S):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


class Harness(Node):
    """fake の /joy・姿勢・自己位置の状態を出し、Path と /diagnostics を記録する。"""

    def __init__(self):
        super().__init__("gamepad_test_harness")
        self.is_pose_published = True
        self.is_status_published = True
        self.pose_x = 1.0
        self.localization_state = LocalizationStatus.TRACKING
        self.localization_mode = LocalizationStatus.MODE_LOCALIZATION
        self.paths: list[Path] = []
        self.diagnostics: list[DiagnosticStatus] = []
        self.joy_publisher = self.create_publisher(Joy, "/joy", 10)
        self.pose_publisher = self.create_publisher(PoseStamped, "/lightnav/pose", 10)
        self.status_publisher = self.create_publisher(
            LocalizationStatus, "/lightnav/localization/status", LATCHED_QOS)
        self.create_subscription(Path, "/lightnav/gamepad_waypoints", self.paths.append, LATCHED_QOS)
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        self.create_timer(0.05, self._publish_pose)
        self.create_timer(0.1, self._publish_status)

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        self.diagnostics.extend(s for s in message.status if s.name == DIAGNOSTIC_NAME)

    def _publish_pose(self) -> None:
        if not self.is_pose_published:
            return
        message = PoseStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x = self.pose_x
        message.pose.position.y = 2.0
        message.pose.orientation.z = math.sin(0.25)  # yaw = 0.5 rad
        message.pose.orientation.w = math.cos(0.25)
        self.pose_publisher.publish(message)

    def _publish_status(self) -> None:
        if not self.is_status_published:
            return
        message = LocalizationStatus()
        message.header.stamp = self.get_clock().now().to_msg()
        message.state = self.localization_state
        message.mode = self.localization_mode
        self.status_publisher.publish(message)

    def publish_buttons(self, pressed_buttons=()):
        message = Joy()
        message.buttons = [1 if index in pressed_buttons else 0 for index in range(BUTTON_COUNT)]
        self.joy_publisher.publish(message)

    def press(self, button: int) -> None:
        """離した状態を送ってから、押す、離す（実機の joy_node が変化ごとに出す列）。"""
        self.publish_buttons()
        time.sleep(0.1)
        self.publish_buttons({button})
        time.sleep(0.1)
        self.publish_buttons()

    def last_diagnostic(self) -> DiagnosticStatus | None:
        return self.diagnostics[-1] if self.diagnostics else None


def read_waypoints(path) -> list:
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    return document["waypoints"]


def only_waypoint_file(directory):
    files = sorted(directory.glob("gamepad_*.yaml"))
    assert len(files) == 1, files
    return files[0]


@contextlib.contextmanager
def running_nodes(*nodes):
    executor = MultiThreadedExecutor(num_threads=4)
    for node in nodes:
        executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        yield
    finally:
        executor.shutdown()
        thread.join(timeout=2.0)
        for node in nodes:
            node.destroy_node()


@pytest.fixture
def rig_factory(tmp_path):
    if not rclpy.ok():
        rclpy.init()

    @contextlib.contextmanager
    def make(**parameters):
        overrides = [Parameter("output_directory", value=str(tmp_path))]
        overrides += [Parameter(name, value=value) for name, value in parameters.items()]
        node = GamepadWaypointsNode(parameter_overrides=overrides)
        harness = Harness()
        with running_nodes(node, harness):
            assert wait_until(lambda: harness.last_diagnostic() is not None)
            assert wait_until(lambda: harness.joy_publisher.get_subscription_count() >= 1)
            time.sleep(0.3)  # 姿勢と状態が node に届くのを待つ
            yield node, harness

    return make


def test_register_button_press_writes_one_waypoint_and_publishes_path(rig_factory, tmp_path):
    with rig_factory() as (_node, harness):
        harness.press(REGISTER_BUTTON)
        assert wait_until(lambda: len(harness.paths) >= 2 and len(harness.paths[-1].poses) == 1)
    waypoints = read_waypoints(only_waypoint_file(tmp_path))
    assert len(waypoints) == 1
    assert waypoints[0]["x"] == pytest.approx(1.0)
    assert waypoints[0]["y"] == pytest.approx(2.0)
    assert waypoints[0]["yaw"] == pytest.approx(0.5)
    assert "stamp" in waypoints[0]
    published = harness.paths[-1].poses[0].pose.position
    assert (published.x, published.y) == pytest.approx((1.0, 2.0))
    assert harness.paths[-1].header.frame_id == "map"


def test_undo_removes_last_waypoint_and_empty_file_keeps_the_name(rig_factory, tmp_path):
    with rig_factory() as (_node, harness):
        harness.pose_x = 1.0
        harness.press(REGISTER_BUTTON)
        harness.pose_x = 3.0
        harness.press(REGISTER_BUTTON)
        assert wait_until(lambda: len(read_waypoints(only_waypoint_file(tmp_path))) == 2)
        harness.press(UNDO_BUTTON)
        assert wait_until(lambda: len(read_waypoints(only_waypoint_file(tmp_path))) == 1)
        assert read_waypoints(only_waypoint_file(tmp_path))[0]["x"] == pytest.approx(1.0)
        harness.press(UNDO_BUTTON)
        assert wait_until(lambda: read_waypoints(only_waypoint_file(tmp_path)) == [])
        harness.press(UNDO_BUTTON)  # 0 点での取り消しは何も書かず、理由を出す
        assert wait_until(lambda: "取り消す点が無い" in harness.last_diagnostic().values[3].value)


@pytest.mark.parametrize("state_name,state", [
    ("INITIALIZING", LocalizationStatus.INITIALIZING),
    ("LOST", LocalizationStatus.LOST),
    ("INPUT_STALE", LocalizationStatus.INPUT_STALE),
])
def test_register_is_rejected_in_states_that_are_not_allowed(rig_factory, tmp_path, state_name, state):
    with rig_factory() as (_node, harness):
        harness.localization_state = state
        time.sleep(0.4)
        harness.press(REGISTER_BUTTON)
        assert wait_until(lambda: harness.last_diagnostic().level == DiagnosticStatus.WARN)
        assert state_name in harness.last_diagnostic().message
        assert state_name in harness.last_diagnostic().values[3].value
    assert read_waypoints(only_waypoint_file(tmp_path)) == []


@pytest.mark.parametrize("state", [
    LocalizationStatus.TRACKING, LocalizationStatus.ODOM_ONLY, LocalizationStatus.GPS_ONLY])
def test_register_works_in_default_allowed_states_during_mapping(rig_factory, tmp_path, state):
    with rig_factory() as (_node, harness):
        harness.localization_state = state
        harness.localization_mode = LocalizationStatus.MODE_MAPPING
        time.sleep(0.4)
        harness.press(REGISTER_BUTTON)
        assert wait_until(lambda: len(read_waypoints(only_waypoint_file(tmp_path))) == 1)


def test_allowed_states_parameter_narrows_what_is_accepted(rig_factory, tmp_path):
    with rig_factory(allowed_states=["TRACKING"]) as (_node, harness):
        harness.localization_state = LocalizationStatus.ODOM_ONLY
        time.sleep(0.4)
        harness.press(REGISTER_BUTTON)
        assert wait_until(lambda: harness.last_diagnostic().level == DiagnosticStatus.WARN)
    assert read_waypoints(only_waypoint_file(tmp_path)) == []


def test_stale_pose_or_status_is_rejected(rig_factory, tmp_path):
    with rig_factory(pose_timeout_s=0.3, status_timeout_s=0.5) as (_node, harness):
        harness.is_pose_published = False
        time.sleep(0.6)
        harness.press(REGISTER_BUTTON)
        assert wait_until(lambda: "姿勢が古い" in harness.last_diagnostic().message)
        harness.is_pose_published = True
        harness.is_status_published = False
        time.sleep(0.8)
        harness.press(REGISTER_BUTTON)
        assert wait_until(lambda: "状態が古い" in harness.last_diagnostic().message)
    assert read_waypoints(only_waypoint_file(tmp_path)) == []


def test_held_button_registers_only_once_and_a_button_held_at_startup_is_ignored(
    rig_factory, tmp_path
):
    with rig_factory() as (_node, harness):
        harness.publish_buttons({REGISTER_BUTTON})  # 起動後の最初の 1 通は基準にするだけ
        time.sleep(0.1)
        harness.publish_buttons({REGISTER_BUTTON})
        time.sleep(0.2)
        assert read_waypoints(only_waypoint_file(tmp_path)) == []
        harness.publish_buttons()
        time.sleep(0.1)
        for _ in range(5):  # autorepeat で押しっぱなしの Joy が繰り返し届く
            harness.publish_buttons({REGISTER_BUTTON})
            time.sleep(0.05)
        harness.publish_buttons()
        assert wait_until(lambda: len(read_waypoints(only_waypoint_file(tmp_path))) == 1)
        time.sleep(0.3)
    assert len(read_waypoints(only_waypoint_file(tmp_path))) == 1


def test_other_buttons_do_not_register(rig_factory, tmp_path):
    with rig_factory() as (_node, harness):
        for button in (0, 6, 7, 3, 8):
            harness.press(button)
        time.sleep(0.3)
    assert read_waypoints(only_waypoint_file(tmp_path)) == []


def test_resume_file_appends_to_the_previous_file(rig_factory, tmp_path):
    previous = tmp_path / "gamepad_previous.yaml"
    previous.write_text(
        "frame_id: map\nwaypoints:\n- {x: 10.0, y: 20.0, yaw: 0.0, stamp: 5.0}\n", encoding="utf-8")
    with rig_factory(resume_file=str(previous)) as (_node, harness):
        assert wait_until(lambda: harness.paths and len(harness.paths[-1].poses) == 1)
        harness.press(REGISTER_BUTTON)
        assert wait_until(lambda: len(read_waypoints(previous)) == 2)
    assert [point["x"] for point in read_waypoints(previous)] == pytest.approx([10.0, 1.0])
    assert sorted(path.name for path in tmp_path.glob("gamepad_*.yaml")) == ["gamepad_previous.yaml"]


def test_node_only_publishes_path_and_diagnostics(rig_factory):
    with rig_factory() as (node, _harness):
        publishers = node.get_publisher_names_and_types_by_node(node.get_name(), node.get_namespace())
        topic_names = {name for name, _ in publishers}
        assert topic_names - {"/rosout", "/parameter_events"} == {
            "/lightnav/gamepad_waypoints", "/diagnostics"}


def test_second_node_gets_its_own_file_and_both_report_each_other(rig_factory, tmp_path):
    with rig_factory() as (_first_node, harness):
        second_node = GamepadWaypointsNode(
            parameter_overrides=[Parameter("output_directory", value=str(tmp_path))])
        with running_nodes(second_node):
            assert len(list(tmp_path.glob("gamepad_*.yaml"))) == 2
            assert wait_until(
                lambda: harness.last_diagnostic().level == DiagnosticStatus.WARN
                and "別の gamepad_waypoints" in harness.last_diagnostic().message, 8.0)


@pytest.mark.parametrize("parameters", [
    {"register_button": 4, "undo_button": 4},
    {"register_button": 0},
    {"undo_button": 7},
    {"allowed_states": ["NOT_A_STATE"]},
    {"pose_timeout_s": 0.0},
    {"resume_file": "missing_file.yaml"},
])
def test_unsafe_parameters_stop_startup(tmp_path, parameters):
    if not rclpy.ok():
        rclpy.init()
    overrides = [Parameter("output_directory", value=str(tmp_path))]
    overrides += [Parameter(name, value=value) for name, value in parameters.items()]
    with pytest.raises(GamepadConfigurationError):
        GamepadWaypointsNode(parameter_overrides=overrides)
