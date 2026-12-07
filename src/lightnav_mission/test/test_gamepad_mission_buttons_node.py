"""gamepad_mission_buttons ノードを fake の /joy と fake の mission サービス（または本物の mission_node）で動かす試験。"""

import contextlib
import subprocess
import sys
import threading
import time

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from lightnav_mission.gamepad_mission_buttons import (
    DIAGNOSTIC_NAME,
    GamepadMissionButtonsNode,
)
from lightnav_mission.gamepad_mission_buttons_logic import ButtonCommand
from lightnav_mission.gamepad_waypoints_logic import GamepadConfigurationError
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy
from std_srvs.srv import Trigger
from test_mission_arrival_actions import WAYPOINT_X, arrive_at, waypoint
from test_mission_node import wait_until

from lightnav_mission import gamepad_mission_buttons as gamepad_mission_buttons_module
from lightnav_msgs.msg import LocalizationStatus, Waypoint

PAUSE_BUTTON = 3  # Y
RESUME_MANUAL_BUTTON = 2  # X
DEADMAN_BUTTON = 0
BUTTON_COUNT = 11
JOY_PERIOD_S = 0.05  # joy_node の autorepeat 20 Hz

# CI と共有のビルド機は executor が遅れることがある（既存の試験の 5 s で間欠的に落ちるのを確かめた）。この試験の待ちは長めにする。
SLOW_EXECUTOR_TIMEOUT_S = 10.0


def wait_long(predicate):
    return wait_until(predicate, SLOW_EXECUTOR_TIMEOUT_S)


class FakeMission(Node):
    """/joy を出し、mission の pause・resume_manual の代わりに応答して、呼ばれた回数を数える。"""

    def __init__(self, has_services=True):
        super().__init__("gamepad_mission_buttons_test_harness")
        self.calls = {"pause": 0, "resume_manual": 0}
        self.responses = {"pause": (True, ""), "resume_manual": (True, "")}
        self.response_delay_s = 0.0
        self.diagnostics: list[DiagnosticStatus] = []
        self.joy_publisher = self.create_publisher(Joy, "/joy", 10)
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        if has_services:
            self.create_service(Trigger, "/lightnav/mission/pause", self._service_handler("pause"))
            self.create_service(Trigger, "/lightnav/mission/resume_manual", self._service_handler("resume_manual"))

    def _service_handler(self, name):
        def handle(_request, response):
            self.calls[name] += 1
            time.sleep(self.response_delay_s)
            response.success, response.message = self.responses[name]
            return response
        return handle

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        self.diagnostics.extend(status for status in message.status if status.name == DIAGNOSTIC_NAME)

    def last_value(self, key: str) -> str:
        return {entry.key: entry.value for entry in self.diagnostics[-1].values}[key] if self.diagnostics else ""

    def has_event(self, event: str) -> bool:
        return self.last_value("last_event") == event


def publish_buttons(joy_node, pressed_buttons=()):
    message = Joy()
    message.buttons = [1 if index in pressed_buttons else 0 for index in range(BUTTON_COUNT)]
    joy_node.joy_publisher.publish(message)


def press(joy_node, *pressed_buttons, held_messages=1):
    """離した状態を送ってから、押したまま held_messages 通（autorepeat）、離す。"""
    publish_buttons(joy_node)
    time.sleep(0.1)
    for _ in range(held_messages):
        publish_buttons(joy_node, set(pressed_buttons))
        time.sleep(JOY_PERIOD_S)
    time.sleep(0.05)
    publish_buttons(joy_node)


@contextlib.contextmanager
def spinning(*nodes):
    """ノードごとに別の単一スレッドの executor で回す（応答の遅い fake のサービスが、被試験ノードを止めない）。"""
    executors, threads = [], []
    for node in nodes:
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        executors.append(executor)
        threads.append(thread)
    try:
        yield
    finally:
        for executor, thread in zip(executors, threads, strict=True):
            executor.shutdown()
            thread.join(timeout=2.0)
        for node in nodes:
            node.destroy_node()


@pytest.fixture
def ros_context():
    if not rclpy.ok():
        rclpy.init()
    yield


def make_buttons_node(**parameters):
    return GamepadMissionButtonsNode(parameter_overrides=[
        Parameter(name, value=value) for name, value in parameters.items()])


@pytest.fixture
def buttons_rig(ros_context):
    """被試験ノードと、サービスを持つ fake の mission。サービスが見えてから返す。"""
    fake_mission = FakeMission()
    buttons_node = make_buttons_node(response_timeout_s=0.5)
    with spinning(buttons_node, fake_mission):
        assert wait_long(lambda: all(
            mission_button.client.service_is_ready() for mission_button in buttons_node._buttons.values()))
        publish_buttons(fake_mission)  # 最初の 1 通（基準）
        time.sleep(0.2)
        yield buttons_node, fake_mission


def test_y_calls_pause_once_and_reports_that_mission_accepted(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    press(fake_mission, PAUSE_BUTTON)
    assert wait_long(lambda: fake_mission.has_event("accepted"))
    assert fake_mission.calls == {"pause": 1, "resume_manual": 0}
    assert "pause" in fake_mission.last_value("last_button")
    assert fake_mission.diagnostics[-1].level == DiagnosticStatus.OK


def test_x_calls_resume_manual_once(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    press(fake_mission, RESUME_MANUAL_BUTTON)
    assert wait_long(lambda: fake_mission.has_event("accepted"))
    assert fake_mission.calls == {"pause": 0, "resume_manual": 1}


def test_a_held_button_with_autorepeat_calls_only_once(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    press(fake_mission, PAUSE_BUTTON, held_messages=20)  # 1 秒押したまま（20 Hz）
    time.sleep(0.3)
    assert fake_mission.calls["pause"] == 1


def test_a_second_press_calls_again(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    press(fake_mission, RESUME_MANUAL_BUTTON)
    assert wait_long(lambda: fake_mission.calls["resume_manual"] == 1)
    time.sleep(0.2)
    press(fake_mission, RESUME_MANUAL_BUTTON)
    assert wait_long(lambda: fake_mission.calls["resume_manual"] == 2)


def test_both_pressed_together_calls_only_pause(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    press(fake_mission, PAUSE_BUTTON, RESUME_MANUAL_BUTTON)
    assert wait_long(lambda: fake_mission.calls["pause"] == 1)
    time.sleep(0.3)
    assert fake_mission.calls == {"pause": 1, "resume_manual": 0}


def test_y_pressed_while_x_is_held_calls_pause(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    publish_buttons(fake_mission, {RESUME_MANUAL_BUTTON})  # X で走り出し、握ったまま
    assert wait_long(lambda: fake_mission.calls["resume_manual"] == 1)
    publish_buttons(fake_mission, {RESUME_MANUAL_BUTTON})  # autorepeat
    time.sleep(0.1)
    publish_buttons(fake_mission, {RESUME_MANUAL_BUTTON, PAUSE_BUTTON})
    assert wait_long(lambda: fake_mission.calls["pause"] == 1)
    time.sleep(0.2)
    assert fake_mission.calls == {"pause": 1, "resume_manual": 1}


def test_x_pressed_while_y_is_held_calls_nothing_and_is_reported(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    publish_buttons(fake_mission)
    time.sleep(0.1)
    publish_buttons(fake_mission, {PAUSE_BUTTON})
    assert wait_long(lambda: fake_mission.calls["pause"] == 1)
    publish_buttons(fake_mission, {PAUSE_BUTTON, RESUME_MANUAL_BUTTON})
    assert wait_long(lambda: fake_mission.has_event("ignored"))
    time.sleep(0.3)
    assert fake_mission.calls == {"pause": 1, "resume_manual": 0}
    assert fake_mission.diagnostics[-1].level == DiagnosticStatus.WARN


def test_y_works_while_the_deadman_is_held(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    publish_buttons(fake_mission, {DEADMAN_BUTTON})
    time.sleep(0.1)
    publish_buttons(fake_mission, {DEADMAN_BUTTON, PAUSE_BUTTON})
    assert wait_long(lambda: fake_mission.calls["pause"] == 1)


def test_other_buttons_call_nothing(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    for button in (0, 1, 4, 5, 6, 7, 8, 9, 10):
        press(fake_mission, button)
    time.sleep(0.3)
    assert fake_mission.calls == {"pause": 0, "resume_manual": 0}


def test_a_refusal_is_reported_with_the_reason_of_mission(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    fake_mission.responses["resume_manual"] = (False, "手動区間（MANUAL）ではない（今は FOLLOWING）")
    press(fake_mission, RESUME_MANUAL_BUTTON)
    assert wait_long(lambda: fake_mission.has_event("refused"))
    assert "今は FOLLOWING" in fake_mission.last_value("last_event_detail")
    assert fake_mission.diagnostics[-1].level == DiagnosticStatus.WARN
    assert "今は FOLLOWING" in fake_mission.diagnostics[-1].message


def test_no_response_within_the_timeout_is_reported_and_a_late_reply_is_ignored(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    fake_mission.response_delay_s = 1.5  # response_timeout_s（0.5 s）より長い
    press(fake_mission, PAUSE_BUTTON)
    assert wait_long(lambda: fake_mission.has_event("timed_out"))
    time.sleep(1.5)  # 遅れて来た応答で accepted に戻さない
    assert fake_mission.has_event("timed_out")


def test_a_press_while_the_previous_call_is_pending_does_not_call_again(buttons_rig):
    _buttons_node, fake_mission = buttons_rig
    fake_mission.response_delay_s = 0.4
    press(fake_mission, PAUSE_BUTTON)
    press(fake_mission, PAUSE_BUTTON)
    assert wait_long(lambda: fake_mission.has_event("accepted"))
    time.sleep(0.3)
    assert fake_mission.calls["pause"] == 1


def test_the_first_message_is_only_a_baseline(ros_context):
    fake_mission = FakeMission()
    buttons_node = make_buttons_node()
    with spinning(buttons_node, fake_mission):
        assert wait_long(lambda: all(
            mission_button.client.service_is_ready() for mission_button in buttons_node._buttons.values()))
        publish_buttons(fake_mission, {PAUSE_BUTTON})  # 押したまま起動した
        time.sleep(0.3)
        publish_buttons(fake_mission, {PAUSE_BUTTON})
        time.sleep(0.3)
        assert fake_mission.calls["pause"] == 0
        publish_buttons(fake_mission)
        time.sleep(0.1)
        publish_buttons(fake_mission, {PAUSE_BUTTON})  # 離して押し直せば効く
        assert wait_long(lambda: fake_mission.calls["pause"] == 1)


def test_an_unavailable_service_is_reported_and_not_called(ros_context):
    fake_mission = FakeMission(has_services=False)
    buttons_node = make_buttons_node()
    with spinning(buttons_node, fake_mission):
        publish_buttons(fake_mission)
        time.sleep(0.2)
        press(fake_mission, RESUME_MANUAL_BUTTON)
        assert wait_long(lambda: fake_mission.has_event("unavailable"))
        assert "/lightnav/mission/resume_manual" in fake_mission.last_value("last_event_detail")
        assert fake_mission.diagnostics[-1].level == DiagnosticStatus.WARN


def test_the_node_has_only_the_two_mission_clients_and_publishes_only_diagnostics(ros_context):
    buttons_node = make_buttons_node()
    with spinning(buttons_node):
        clients = buttons_node.get_client_names_and_types_by_node(
            buttons_node.get_name(), buttons_node.get_namespace())
        topics = buttons_node.get_publisher_names_and_types_by_node(
            buttons_node.get_name(), buttons_node.get_namespace())
        names = sorted(name for name, _types in clients)
        assert names == ["/lightnav/mission/pause", "/lightnav/mission/resume_manual"]
        assert {name for name, _types in topics} <= {"/diagnostics", "/rosout", "/parameter_events"}


def test_parameters_cannot_be_changed_while_running(ros_context):
    buttons_node = make_buttons_node()
    try:
        result = buttons_node.set_parameters([Parameter("pause_button", value=1)])[0]
        assert not result.successful
    finally:
        buttons_node.destroy_node()


@pytest.mark.parametrize("parameters", [
    {"pause_button": 0},  # デッドマン
    {"resume_manual_button": 5},  # gamepad_waypoints の登録
    {"pause_button": 2, "resume_manual_button": 2},
    {"response_timeout_s": 0.0},
])
def test_unsafe_parameters_stop_startup(ros_context, parameters):
    with pytest.raises(GamepadConfigurationError):
        make_buttons_node(**parameters)


def test_main_exits_with_code_1_for_an_unsafe_parameter():
    completed = subprocess.run(
        [sys.executable, "-m", "lightnav_mission.gamepad_mission_buttons", "--ros-args", "-p", "pause_button:=7"],
        capture_output=True, text=True, timeout=60, check=False)
    assert completed.returncode == 1
    assert "起動できない" in completed.stderr and "pause_button=7" in completed.stderr


@pytest.mark.parametrize("interruption", [KeyboardInterrupt, ExternalShutdownException])
def test_main_exits_with_code_zero_when_interrupted_while_the_node_is_built(monkeypatch, interruption):
    if rclpy.ok():
        rclpy.shutdown()

    def interrupted_constructor(**_node_kwargs):
        raise interruption()

    monkeypatch.setattr(gamepad_mission_buttons_module, "GamepadMissionButtonsNode", interrupted_constructor)

    assert gamepad_mission_buttons_module.main([]) == 0
    assert not rclpy.ok()


# ---- 本物の mission_node と繋ぐ ----


@pytest.fixture
def mission_with_buttons(rig, monkeypatch):
    """test_mission_node の rig（mission_node と fake の planner・姿勢）に、このノードを足す。"""
    mission, harness = rig
    harness.is_path_status_enabled = True
    # Button ordering is independent of mission input aging under executor delays.
    frozen_time_s = mission._now_s()
    monkeypatch.setattr(mission, "_now_s", lambda: frozen_time_s)
    assert wait_long(lambda: mission._latest_pose_time_s == frozen_time_s)
    harness.joy_publisher = harness.create_publisher(Joy, "/joy", 10)
    harness.localization_publisher.publish(LocalizationStatus(state=LocalizationStatus.TRACKING))
    assert wait_long(lambda: mission._localization_state == LocalizationStatus.TRACKING)
    buttons_node = make_buttons_node()
    with spinning(buttons_node):
        assert wait_long(lambda: all(
            mission_button.client.service_is_ready() for mission_button in buttons_node._buttons.values()))
        publish_buttons(harness)
        time.sleep(0.2)
        yield mission, harness, buttons_node


def test_with_the_real_mission_y_and_x_are_refused_with_reasons_when_idle(mission_with_buttons):
    mission, harness, buttons_node = mission_with_buttons
    press(harness, PAUSE_BUTTON)
    assert wait_long(lambda: buttons_node._last_event == "refused")
    assert "実行中の goal が無い" in buttons_node._last_event_detail
    press(harness, RESUME_MANUAL_BUTTON)
    assert wait_long(lambda: "MANUAL" in buttons_node._last_event_detail)
    assert buttons_node._last_event == "refused"
    assert mission._state.value == "IDLE"


def test_with_the_real_mission_x_leaves_manual_and_y_pauses(mission_with_buttons):
    mission, harness, _buttons_node = mission_with_buttons
    harness.send_waypoint_goal([waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_MANUAL), waypoint(20.0)])
    assert wait_long(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_long(lambda: mission._state.value == "MANUAL")
    press(harness, RESUME_MANUAL_BUTTON)
    assert wait_long(lambda: mission._state.value == "FOLLOWING")
    assert len(harness.planner_requests) == 2
    press(harness, PAUSE_BUTTON)
    assert wait_long(lambda: mission._state.value == "PAUSED")
    assert wait_long(lambda: harness.received_paths[-1].path.poses == [])
    press(harness, RESUME_MANUAL_BUTTON)  # X は PAUSED からは再開しない（ビューアの resume で再開する）
    time.sleep(0.4)
    assert mission._state.value == "PAUSED"


def test_with_the_real_mission_y_pauses_while_x_is_still_held_after_leaving_manual(mission_with_buttons, monkeypatch):
    """MANUAL で X が受理されたあと、X を握ったまま Y を押すと停止する。"""
    mission, harness, buttons_node = mission_with_buttons
    reported = []  # (event, label, detail)
    original_report = buttons_node._report

    def recording_report(event, button_label, detail):
        reported.append((event, button_label, detail))
        original_report(event, button_label, detail)

    monkeypatch.setattr(buttons_node, "_report", recording_report)
    resume_label = buttons_node._buttons[ButtonCommand.RESUME_MANUAL].label
    pause_label = buttons_node._buttons[ButtonCommand.PAUSE].label
    harness.send_waypoint_goal([waypoint(WAYPOINT_X, arrival_action=Waypoint.ARRIVAL_MANUAL), waypoint(20.0)])
    assert wait_long(lambda: harness.non_empty_paths())
    arrive_at(harness, WAYPOINT_X)
    assert wait_long(lambda: mission._state.value == "MANUAL")
    publish_buttons(harness, {RESUME_MANUAL_BUTTON})
    assert wait_long(lambda: any(
        event == "accepted" and label == resume_label
        for event, label, _detail in reported
    )), reported
    publish_buttons(harness, {RESUME_MANUAL_BUTTON, PAUSE_BUTTON})
    assert wait_long(lambda: any(
        label == pause_label and event in ("accepted", "refused", "timed_out") for event, label, _detail in reported)), reported
    assert any(
        event == "accepted" and label == pause_label
        for event, label, _detail in reported
    ), reported  # X を握ったままでも Y で止まる
    time.sleep(0.5)  # 走り出すなら計画が済んで経路が出ている時間
    assert mission._state.value in ("PAUSED", "MANUAL")
    assert harness.received_paths[-1].path.poses == []
    publish_buttons(harness)
