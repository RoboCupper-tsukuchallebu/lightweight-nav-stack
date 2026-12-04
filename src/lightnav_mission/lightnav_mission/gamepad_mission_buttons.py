"""ノード: ゲームパッドのボタンで mission を一時停止し、手動区間から自動に戻す（Issue #108 PR 3）。

/joy の Y（既定 3）を押した瞬間に `/lightnav/mission/pause` を、X（既定 2）を押した瞬間に
`/lightnav/mission/resume_manual` を呼ぶ。受け付けるかどうかは mission が決め、その結果（断った理由を含む）を
ログと /diagnostics に出す。このノードは /cmd_vel も mission の action も触らない。PAUSED からの再開は
ビューアの resume で行う（走り出す操作をパッドの 1 ボタンにしない。X は手動区間からの復帰だけ）。
"""

import sys
import time
from dataclasses import dataclass

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.client import Client
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from sensor_msgs.msg import Joy
from std_srvs.srv import Trigger

from lightnav_mission.gamepad_mission_buttons_logic import (
    DEFAULT_PAUSE_BUTTON,
    DEFAULT_RESERVED_BUTTONS,
    DEFAULT_RESUME_MANUAL_BUTTON,
    ButtonCommand,
    decide_button_command,
    validate_mission_buttons,
    validate_response_timeout,
)
from lightnav_mission.gamepad_waypoints_logic import GamepadConfigurationError

NODE_NAME = "gamepad_mission_buttons"
DIAGNOSTIC_NAME = "gamepad_mission_buttons: buttons"
DIAGNOSTIC_HARDWARE_ID = "lightnav"
DIAGNOSTICS_PERIOD_S = 1.0
RESPONSE_CHECK_PERIOD_S = 0.1
JOY_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)  # drivers の購読と同じ
# /diagnostics の last_event の値。理由などの文章は last_event_detail。
EVENT_STARTED = "started"
EVENT_REQUESTED = "requested"  # 呼んだ（応答待ち）
EVENT_ACCEPTED = "accepted"  # mission が受け付けた
EVENT_REFUSED = "refused"  # mission が断った（理由は mission の応答）
EVENT_UNAVAILABLE = "unavailable"  # サービスが見えない（mission が動いていない）
EVENT_TIMED_OUT = "timed_out"  # 応答が response_timeout_s 以内に来なかった
EVENT_IGNORED = "ignored"  # Y を押したまま X を押した・前の呼び出しの応答待ち
WARNING_EVENTS = (EVENT_REFUSED, EVENT_UNAVAILABLE, EVENT_TIMED_OUT, EVENT_IGNORED)

PARAMETER_DEFAULTS = {
    "joy_topic": "/joy",
    "pause_button": DEFAULT_PAUSE_BUTTON,
    "resume_manual_button": DEFAULT_RESUME_MANUAL_BUTTON,
    "reserved_buttons": list(DEFAULT_RESERVED_BUTTONS),
    "pause_service": "/lightnav/mission/pause",
    "resume_manual_service": "/lightnav/mission/resume_manual",
    "response_timeout_s": 2.0,
}


@dataclass(frozen=True)
class PendingCall:
    future: Future
    started_s: float


@dataclass(frozen=True)
class MissionButton:
    """1 つのボタンと、押したときに呼ぶサービス。"""

    label: str  # ログに出す名前（"Y: pause" など）
    button: int
    service_name: str
    client: Client


class GamepadMissionButtonsNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__(NODE_NAME, **node_kwargs)
        for name, default in PARAMETER_DEFAULTS.items():
            self.declare_parameter(name, default, ParameterDescriptor(read_only=True))
        parameters = {name: self.get_parameter(name).value for name in PARAMETER_DEFAULTS}
        self._pause_button = parameters["pause_button"]
        self._resume_manual_button = parameters["resume_manual_button"]
        validate_mission_buttons(self._pause_button, self._resume_manual_button, parameters["reserved_buttons"])
        self._response_timeout_s = parameters["response_timeout_s"]
        validate_response_timeout(self._response_timeout_s)

        self._buttons = {
            ButtonCommand.PAUSE: MissionButton(
                f"ボタン {self._pause_button}（pause）", self._pause_button, parameters["pause_service"],
                self.create_client(Trigger, parameters["pause_service"])),
            ButtonCommand.RESUME_MANUAL: MissionButton(
                f"ボタン {self._resume_manual_button}（resume_manual）", self._resume_manual_button,
                parameters["resume_manual_service"],
                self.create_client(Trigger, parameters["resume_manual_service"])),
        }
        self._pending_calls: dict[ButtonCommand, PendingCall] = {}
        self._previous_buttons: tuple[int, ...] | None = None
        self._button_count: int | None = None
        self._last_event, self._last_button, self._last_event_detail = EVENT_STARTED, "", ""

        self._diagnostics_publisher = self.create_publisher(
            DiagnosticArray, "/diagnostics", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Joy, parameters["joy_topic"], self._on_joy, JOY_QOS)
        self.create_timer(RESPONSE_CHECK_PERIOD_S, self._check_response_timeouts)
        self.create_timer(DIAGNOSTICS_PERIOD_S, self._publish_diagnostics)
        self._publish_diagnostics()
        self.get_logger().info(
            f"起動した: pause = ボタン {self._pause_button}（{parameters['pause_service']}）、"
            f"手動区間から自動に戻す = ボタン {self._resume_manual_button}（{parameters['resume_manual_service']}）")

    # ---- 入力 ----

    @staticmethod
    def _now_s() -> float:
        return time.monotonic()

    def _on_joy(self, message: Joy) -> None:
        buttons = tuple(message.buttons)
        self._check_button_count(len(buttons))
        command = decide_button_command(
            self._previous_buttons, buttons, self._pause_button, self._resume_manual_button)
        self._previous_buttons = buttons
        if command is ButtonCommand.NONE:
            return
        if command is ButtonCommand.RESUME_MANUAL_SUPPRESSED:
            self._report(
                EVENT_IGNORED, self._buttons[ButtonCommand.RESUME_MANUAL].label,
                f"ボタン {self._pause_button}（pause）が押されている。走り出す resume_manual は呼ばない")
            return
        self._call_mission(command)

    def _check_button_count(self, button_count: int) -> None:
        """番号が /joy の配列より大きいと、押しても何も起きない。最初に知らせる。"""
        if self._button_count is not None:
            return
        self._button_count = button_count
        if self._is_button_out_of_range():
            self.get_logger().warn(
                f"/joy の buttons は {button_count} 個で、pause = {self._pause_button}・"
                f"resume_manual = {self._resume_manual_button} に届かない。ボタン番号を確かめる")
            self._publish_diagnostics()

    def _is_button_out_of_range(self) -> bool:
        return self._button_count is not None and max(
            self._pause_button, self._resume_manual_button) >= self._button_count

    # ---- サービスの呼び出し ----

    def _call_mission(self, command: ButtonCommand) -> None:
        mission_button = self._buttons[command]
        if command in self._pending_calls:
            self._report(EVENT_IGNORED, mission_button.label, "前に押した分の応答を待っている。今回は呼ばない")
            return
        if not mission_button.client.service_is_ready():
            self._report(
                EVENT_UNAVAILABLE, mission_button.label,
                f"{mission_button.service_name} が見えない（mission が動いていない）。呼ばなかった")
            return
        future = mission_button.client.call_async(Trigger.Request())
        self._pending_calls[command] = PendingCall(future, self._now_s())
        future.add_done_callback(lambda done_future: self._on_response(command, done_future))
        self._report(EVENT_REQUESTED, mission_button.label, f"{mission_button.service_name} を呼んだ")

    def _on_response(self, command: ButtonCommand, future: Future) -> None:
        pending = self._pending_calls.get(command)
        if pending is None or pending.future is not future:
            return  # 時間切れで諦めた呼び出しの、遅れて来た応答
        del self._pending_calls[command]
        mission_button = self._buttons[command]
        if future.cancelled() or future.exception() is not None:
            self._report(EVENT_REFUSED, mission_button.label, f"呼び出しに失敗した: {future.exception()!r}")
            return
        response = future.result()
        if response.success:
            self._report(EVENT_ACCEPTED, mission_button.label, "mission が受け付けた")
        else:
            self._report(EVENT_REFUSED, mission_button.label, f"mission が断った: {response.message}")

    def _check_response_timeouts(self) -> None:
        now_s = self._now_s()
        for command, pending in list(self._pending_calls.items()):
            if now_s - pending.started_s < self._response_timeout_s:
                continue
            del self._pending_calls[command]
            mission_button = self._buttons[command]
            mission_button.client.remove_pending_request(pending.future)
            pending.future.cancel()
            self._report(
                EVENT_TIMED_OUT, mission_button.label,
                f"{mission_button.service_name} の応答が {self._response_timeout_s:g} s 以内に来なかった"
                "（受け付けられたかは分からない。ビューアで mission の状態を確かめる）")

    # ---- 通知 ----

    def _report(self, event: str, button_label: str, detail: str) -> None:
        self._last_event, self._last_button, self._last_event_detail = event, button_label, detail
        text = f"{button_label}: {detail}"
        if event in WARNING_EVENTS:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        self._publish_diagnostics()

    def _publish_diagnostics(self) -> None:
        unavailable_services = [
            mission_button.service_name for mission_button in self._buttons.values()
            if not mission_button.client.service_is_ready()]
        if self._is_button_out_of_range():
            level = DiagnosticStatus.WARN
            message = f"/joy の buttons が {self._button_count} 個で、設定したボタンに届かない"
        elif unavailable_services:
            level, message = DiagnosticStatus.WARN, f"サービスが見えない: {', '.join(unavailable_services)}"
        elif self._last_event in WARNING_EVENTS:
            level, message = DiagnosticStatus.WARN, f"{self._last_button}: {self._last_event_detail}"
        else:
            level, message = DiagnosticStatus.OK, "ボタンを使える"
        values = {
            "pause_button": str(self._pause_button),
            "resume_manual_button": str(self._resume_manual_button),
            "last_event": self._last_event,
            "last_button": self._last_button,
            "last_event_detail": self._last_event_detail,
        }
        status = DiagnosticStatus(
            level=level, name=DIAGNOSTIC_NAME, message=message, hardware_id=DIAGNOSTIC_HARDWARE_ID,
            values=[KeyValue(key=key, value=value) for key, value in values.items()])
        array = DiagnosticArray(status=[status])
        array.header.stamp = self.get_clock().now().to_msg()
        self._diagnostics_publisher.publish(array)


def main(argv=None) -> int:
    rclpy.init(args=argv)
    try:
        node = GamepadMissionButtonsNode()
    except (KeyboardInterrupt, ExternalShutdownException):
        # SIGINT (docker compose stop) arrived while the node was being built: that is a stop request, not a failure.
        if rclpy.ok():
            rclpy.shutdown()
        return 0
    except GamepadConfigurationError as error:
        print(f"{NODE_NAME} を起動できない: {error}", file=sys.stderr)
        rclpy.shutdown()
        return 1
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
