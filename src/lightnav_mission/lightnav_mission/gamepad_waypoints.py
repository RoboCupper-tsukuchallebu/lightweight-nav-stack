"""ノード: ゲームパッドのボタンで waypoint を登録・取り消しし、YAML に保存する（Issue #109）。

/joy の登録ボタンの押した瞬間に、今の /lightnav/pose を 1 点追加し、取り消しボタンで直前の点を消す。
押すたびにファイルを原子的に書き直す（`send_waypoints` がそのまま読める形）。
このノードは /cmd_vel も mission の action も触らない。publisher は Path と /diagnostics だけ。
"""

import math
import os
import sys
import time

import rclpy
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Joy

from lightnav_mission.gamepad_waypoint_store import (
    claim_new_waypoint_file,
    load_existing_records,
    save_records,
)
from lightnav_mission.gamepad_waypoints_logic import (
    DEFAULT_ALLOWED_STATES,
    DEFAULT_RESERVED_BUTTONS,
    EXPECTED_FRAME_ID,
    GamepadConfigurationError,
    RegistrationContext,
    describe_localization,
    detect_press,
    find_registration_rejection,
    parse_allowed_states,
    validate_buttons,
    validate_timeouts,
)
from lightnav_mission.record_waypoints import yaw_from_quaternion
from lightnav_mission.waypoint_files import WaypointFileError, WaypointRecord
from lightnav_msgs.msg import LocalizationStatus

NODE_NAME = "gamepad_waypoints"
DIAGNOSTIC_NAME = "gamepad_waypoints: recorder"
DIAGNOSTIC_HARDWARE_ID = "lightnav"
DIAGNOSTICS_PERIOD_S = 1.0
STATUS_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
PATH_QOS = STATUS_QOS
EVENT_SUCCESS = "success"
EVENT_REJECTION = "rejection"
EVENT_WRITE_FAILURE = "write_failure"  # 次に保存できるまで /diagnostics を ERROR にする

PARAMETER_DEFAULTS = {
    "joy_topic": "/joy",
    "pose_topic": "/lightnav/pose",
    "localization_status_topic": "/lightnav/localization/status",
    "path_topic": "/lightnav/gamepad_waypoints",
    "register_button": 5,
    "undo_button": 4,
    "reserved_buttons": list(DEFAULT_RESERVED_BUTTONS),
    "allowed_states": list(DEFAULT_ALLOWED_STATES),
    "pose_timeout_s": 0.5,
    "status_timeout_s": 2.0,
    "output_directory": "/data/waypoints",
    "resume_file": "",
}


class GamepadWaypointsNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__(NODE_NAME, **node_kwargs)
        for name, default in PARAMETER_DEFAULTS.items():
            self.declare_parameter(name, default, ParameterDescriptor(read_only=True))
        parameters = {name: self.get_parameter(name).value for name in PARAMETER_DEFAULTS}
        self._register_button = parameters["register_button"]
        self._undo_button = parameters["undo_button"]
        validate_buttons(self._register_button, self._undo_button, parameters["reserved_buttons"])
        self._allowed_states = parse_allowed_states(parameters["allowed_states"])
        self._pose_timeout_s = parameters["pose_timeout_s"]
        self._status_timeout_s = parameters["status_timeout_s"]
        validate_timeouts(self._pose_timeout_s, self._status_timeout_s)

        self._waypoint_path, self._records = self._open_waypoint_file(
            parameters["resume_file"], parameters["output_directory"])
        self._previous_buttons: tuple[int, ...] | None = None
        self._latest_pose: PoseStamped | None = None
        self._pose_received_at = 0.0
        self._localization_status: LocalizationStatus | None = None
        self._status_received_at = 0.0
        self._last_event = "起動"
        self._last_event_kind = EVENT_SUCCESS
        self._peer_count = 0

        self._path_publisher = self.create_publisher(Path, parameters["path_topic"], PATH_QOS)
        self._diagnostics_publisher = self.create_publisher(
            DiagnosticArray, "/diagnostics", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(
            Joy, parameters["joy_topic"], self._on_joy, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, parameters["pose_topic"], self._on_pose, 10)
        self.create_subscription(
            LocalizationStatus, parameters["localization_status_topic"],
            self._on_localization_status, STATUS_QOS)
        self.create_timer(DIAGNOSTICS_PERIOD_S, self._on_diagnostics_timer)
        self._publish_path()
        self._publish_diagnostics()
        self.get_logger().info(
            f"起動した: {self._waypoint_path}（{len(self._records)} 点）。"
            f"登録 = ボタン {self._register_button}、取り消し = ボタン {self._undo_button}")

    # ---- 起動 ----

    def _open_waypoint_file(self, resume_file: str, output_directory: str):
        """前のファイルに追記するか、新しい名前を押さえる。失敗したら起動しない。"""
        if resume_file:
            if not os.path.isfile(resume_file):
                raise GamepadConfigurationError(f"resume_file が無い: {resume_file}")
            return resume_file, load_existing_records(resume_file)
        return claim_new_waypoint_file(output_directory), ()

    # ---- 入力 ----

    @staticmethod
    def _now_s() -> float:
        return time.monotonic()

    def _on_pose(self, message: PoseStamped) -> None:
        self._latest_pose = message
        self._pose_received_at = self._now_s()

    def _on_localization_status(self, message: LocalizationStatus) -> None:
        self._localization_status = message
        self._status_received_at = self._now_s()

    def _on_joy(self, message: Joy) -> None:
        buttons = tuple(message.buttons)
        previous_buttons = self._previous_buttons
        self._previous_buttons = buttons
        if previous_buttons is None:
            return  # 最初の 1 通は基準にするだけ。押したまま起動しても登録しない
        is_register = detect_press(previous_buttons, buttons, self._register_button)
        is_undo = detect_press(previous_buttons, buttons, self._undo_button)
        if is_register and is_undo:
            self._report_rejection("登録と取り消しが同時に押された。どちらも実行しない")
        elif is_register:
            self._register_current_pose()
        elif is_undo:
            self._undo_last_waypoint()

    # ---- 登録と取り消し ----

    def _build_context(self) -> RegistrationContext:
        now_s = self._now_s()
        pose, status = self._latest_pose, self._localization_status
        return RegistrationContext(
            pose_frame_id=None if pose is None else pose.header.frame_id,
            pose_values=None if pose is None else (
                pose.pose.position.x, pose.pose.position.y,
                yaw_from_quaternion(pose.pose.orientation)),
            seconds_since_pose=None if pose is None else now_s - self._pose_received_at,
            localization_state=None if status is None else status.state,
            localization_mode=None if status is None else status.mode,
            seconds_since_status=None if status is None else now_s - self._status_received_at,
        )

    def _find_rejection(self) -> str:
        return find_registration_rejection(
            self._build_context(), self._allowed_states, self._pose_timeout_s, self._status_timeout_s)

    def _register_current_pose(self) -> None:
        reason = self._find_rejection()
        if reason:
            self._report_rejection(f"登録しなかった: {reason}")
            return
        pose = self._latest_pose
        stamp = pose.header.stamp.sec + pose.header.stamp.nanosec * 1e-9
        record = WaypointRecord(
            x=pose.pose.position.x, y=pose.pose.position.y,
            yaw=yaw_from_quaternion(pose.pose.orientation), stamp=stamp)
        if self._commit_records(self._records + (record,)):
            self._report_success(
                f"登録した #{len(self._records)}: x={record.x:.2f} y={record.y:.2f} "
                f"yaw={record.yaw:.2f}（{self._describe_localization()}）")

    def _undo_last_waypoint(self) -> None:
        if not self._records:
            self._report_rejection("取り消せなかった: 取り消す点が無い")
            return
        removed_number = len(self._records)
        if self._commit_records(self._records[:-1]):
            self._report_success(f"取り消した #{removed_number}（残り {len(self._records)} 点）")

    def _commit_records(self, new_records: tuple[WaypointRecord, ...]) -> bool:
        """ファイルに書けたときだけメモリの点を入れ替える（ファイルと表示を食い違わせない）。"""
        try:
            save_records(self._waypoint_path, new_records)
        except OSError as error:
            self._report_failure(f"ファイルに書けなかった（{self._waypoint_path}）: {error}")
            return False
        self._records = new_records
        self._publish_path()
        return True

    # ---- 通知 ----

    def _describe_localization(self) -> str:
        status = self._localization_status
        return describe_localization(
            None if status is None else status.state, None if status is None else status.mode)

    def _report_success(self, text: str) -> None:
        self._last_event, self._last_event_kind = text, EVENT_SUCCESS
        self.get_logger().info(text)
        self._publish_diagnostics()

    def _report_rejection(self, text: str) -> None:
        self._last_event, self._last_event_kind = text, EVENT_REJECTION
        self.get_logger().warn(text)
        self._publish_diagnostics()

    def _report_failure(self, text: str) -> None:
        self._last_event, self._last_event_kind = text, EVENT_WRITE_FAILURE
        self.get_logger().error(text)
        self._publish_diagnostics()

    def _publish_path(self) -> None:
        path = Path()
        path.header.frame_id = EXPECTED_FRAME_ID
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = [self._record_to_pose(record) for record in self._records]
        self._path_publisher.publish(path)

    @staticmethod
    def _record_to_pose(record: WaypointRecord) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = EXPECTED_FRAME_ID
        if record.stamp is not None:
            whole_seconds = math.floor(record.stamp)
            pose.header.stamp = Time(
                sec=whole_seconds, nanosec=int((record.stamp - whole_seconds) * 1e9))
        pose.pose.position.x = record.x
        pose.pose.position.y = record.y
        yaw = record.yaw or 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _on_diagnostics_timer(self) -> None:
        self._peer_count = self._count_peer_nodes()
        self._publish_diagnostics()

    def _count_peer_nodes(self) -> int:
        """同じ名前のノードが他にも動いているか（同じ /joy で二重に登録してしまう）。"""
        own_namespace = self.get_namespace()
        same_name_nodes = [
            (name, namespace)
            for name, namespace in self.get_node_names_and_namespaces()
            if name == NODE_NAME and namespace == own_namespace
        ]
        return max(0, len(same_name_nodes) - 1)

    def _publish_diagnostics(self) -> None:
        rejection = self._find_rejection()
        if self._last_event_kind == EVENT_WRITE_FAILURE:
            level, message = DiagnosticStatus.ERROR, f"保存に失敗した: {self._last_event}"
        elif self._peer_count:
            level = DiagnosticStatus.WARN
            message = f"別の {NODE_NAME} が動いている（同じボタンで二重に登録される）"
        elif rejection:
            level, message = DiagnosticStatus.WARN, f"登録できない: {rejection}"
        else:
            level, message = DiagnosticStatus.OK, f"登録できる（{len(self._records)} 点）"
        values = {
            "file": self._waypoint_path,
            "waypoint_count": str(len(self._records)),
            "localization": self._describe_localization(),
            "last_event": self._last_event,
            "other_nodes": str(self._peer_count),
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
        node = GamepadWaypointsNode()
    except (GamepadConfigurationError, WaypointFileError, OSError) as error:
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
