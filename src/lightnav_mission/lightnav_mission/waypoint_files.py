"""waypoints.yaml / waypoints_raw.yaml / trajectory.csv の読み書きと補正（ROS 非依存）。"""

import bisect
import csv
import errno
import math
import os
import tempfile
from collections.abc import Sequence
from dataclasses import dataclass, replace

import yaml

from lightnav_mission.mission_logic import (
    ARRIVAL_MANUAL,
    ARRIVAL_PASS,
    ARRIVAL_PAUSE,
    ARRIVAL_STOP,
    ARRIVAL_WAIT,
    find_waypoint_problem,
)

EXPECTED_FRAME_ID = "map"
FLAG_LARGE_CORRECTION = "large_correction"
FLAG_NO_TRAJECTORY = "no_trajectory"
# ディレクトリの fsync を受け付けないファイルシステム（一部のネットワーク・FUSE）の errno。
_DIRECTORY_FSYNC_UNSUPPORTED = frozenset({errno.EINVAL, errno.ENOTSUP, errno.EBADF})
ARRIVAL_ACTION_NAMES = {
    "pass": ARRIVAL_PASS, "stop": ARRIVAL_STOP, "wait": ARRIVAL_WAIT,
    "pause": ARRIVAL_PAUSE, "manual": ARRIVAL_MANUAL,
}
ARRIVAL_ACTION_NAME_BY_VALUE = {value: name for name, value in ARRIVAL_ACTION_NAMES.items()}
TRAJECTORY_COLUMNS = (
    "stamp_sec", "x", "y", "z", "roll", "pitch", "yaw", "position_std_m",
)


class WaypointFileError(ValueError):
    """入力ファイルが契約に合わないときに投げる。"""


@dataclass(frozen=True)
class WaypointRecord:
    x: float
    y: float
    yaw: float | None = None
    stamp: float | None = None
    arrival_radius_m: float = 0.0
    correction_m: float | None = None
    flagged: str | None = None
    position_std_m: float | None = None  # 登録の時点の位置の標準偏差（gamepad_waypoints が残す）
    # 到着時の行動（Issue #108）。既定は従来の動き（中間点 PASS、最後 STOP）。
    profile: str = ""
    arrival_action: int = ARRIVAL_PASS
    wait_s: float = 0.0
    align_heading: bool = False
    heading_rad: float = 0.0


@dataclass(frozen=True)
class PoseSample:
    stamp: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class TrajectoryRow:
    stamp_sec: float
    x: float
    y: float
    yaw: float


def wrap_angle(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def _finite_number(value, field_name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise WaypointFileError(f"{field_name} は数値でなければならない: {value!r}")
    if not math.isfinite(value):
        raise WaypointFileError(f"{field_name} は有限でなければならない: {value!r}")
    return float(value)


def _parse_arrival_action(value, field_name: str) -> int:
    """名前（pass / stop / wait / pause / manual。大文字小文字は問わない）か 0..4 の整数。"""
    if isinstance(value, str) and value.lower() in ARRIVAL_ACTION_NAMES:
        return ARRIVAL_ACTION_NAMES[value.lower()]
    if isinstance(value, int) and not isinstance(value, bool) and value in ARRIVAL_ACTION_NAME_BY_VALUE:
        return value
    raise WaypointFileError(
        f"{field_name} は {sorted(ARRIVAL_ACTION_NAMES)} のどれか（または 0..4）でなければならない: {value!r}")


def _parse_action_fields(entry: dict, prefix: str) -> dict:
    """到着時の行動の欄。省略した欄は WaypointRecord の既定（従来の動き）のまま。"""
    fields = {}
    if "arrival_action" in entry:
        fields["arrival_action"] = _parse_arrival_action(entry["arrival_action"], prefix + ".arrival_action")
    if "profile" in entry:
        if not isinstance(entry["profile"], str):
            raise WaypointFileError(f"{prefix}.profile は文字列でなければならない: {entry['profile']!r}")
        fields["profile"] = entry["profile"]
    if "wait_s" in entry:
        fields["wait_s"] = _finite_number(entry["wait_s"], prefix + ".wait_s")
    if "align_heading" in entry:
        if not isinstance(entry["align_heading"], bool):
            raise WaypointFileError(f"{prefix}.align_heading は true / false でなければならない: {entry['align_heading']!r}")
        fields["align_heading"] = entry["align_heading"]
    if "heading_rad" in entry:
        fields["heading_rad"] = _finite_number(entry["heading_rad"], prefix + ".heading_rad")
    if fields.get("align_heading") and "heading_rad" not in entry:
        raise WaypointFileError(f"{prefix}: align_heading が true のときは heading_rad が必要")
    return fields


def parse_waypoints_document(document) -> list[WaypointRecord]:
    """YAML を読んだ辞書を検証して WaypointRecord の列にする。"""
    if not isinstance(document, dict):
        raise WaypointFileError("トップレベルは辞書でなければならない")
    frame_id = document.get("frame_id", EXPECTED_FRAME_ID)
    if frame_id != EXPECTED_FRAME_ID:
        raise WaypointFileError(f"frame_id は {EXPECTED_FRAME_ID} のみ対応: {frame_id!r}")
    entries = document.get("waypoints")
    if not isinstance(entries, list) or not entries:
        raise WaypointFileError("waypoints は 1 点以上の配列でなければならない")
    records = []
    for index, entry in enumerate(entries):
        if not isinstance(entry, dict):
            raise WaypointFileError(f"waypoints[{index}] は辞書でなければならない")
        prefix = f"waypoints[{index}]"
        radius = _finite_number(entry.get("arrival_radius_m", 0.0), prefix + ".arrival_radius_m")
        if radius < 0.0:
            raise WaypointFileError(f"{prefix}.arrival_radius_m は 0 以上")
        optional = {
            name: _finite_number(entry[name], f"{prefix}.{name}")
            for name in ("yaw", "stamp", "position_std_m")
            if entry.get(name) is not None
        }
        records.append(WaypointRecord(
            x=_finite_number(entry.get("x"), prefix + ".x"),
            y=_finite_number(entry.get("y"), prefix + ".y"),
            arrival_radius_m=radius,
            correction_m=entry.get("correction_m"),
            flagged=entry.get("flagged"),
            **optional,
            **_parse_action_fields(entry, prefix),
        ))
        problem = find_waypoint_problem(records[-1])
        if problem:
            raise WaypointFileError(f"{prefix}: {problem}")
    return records


def load_waypoints_file(path: str) -> list[WaypointRecord]:
    try:
        with open(path, encoding="utf-8") as file:
            document = yaml.safe_load(file)
    except (OSError, ValueError, yaml.YAMLError) as error:
        raise WaypointFileError(f"{path} を読めない: {error}") from error
    return parse_waypoints_document(document)


def waypoint_to_dict(record: WaypointRecord) -> dict:
    entry = {"x": record.x, "y": record.y}
    for name in ("yaw", "stamp", "position_std_m", "correction_m", "flagged"):
        value = getattr(record, name)
        if value is not None:
            entry[name] = value
    if record.arrival_radius_m:
        entry["arrival_radius_m"] = record.arrival_radius_m
    if record.profile:
        entry["profile"] = record.profile
    if record.arrival_action != ARRIVAL_PASS:
        entry["arrival_action"] = ARRIVAL_ACTION_NAME_BY_VALUE[record.arrival_action]
    if record.wait_s:
        entry["wait_s"] = record.wait_s
    if record.align_heading:
        entry["align_heading"] = True
        entry["heading_rad"] = record.heading_rad
    return entry


def build_waypoints_document(records: Sequence[WaypointRecord], **metadata) -> dict:
    return {
        "frame_id": EXPECTED_FRAME_ID,
        **metadata,
        "waypoints": [waypoint_to_dict(record) for record in records],
    }


# ---- record_waypoints の間引き ----

def select_recorded_samples(
    samples: Sequence[PoseSample], spacing_m: float
) -> list[PoseSample]:
    """最初の点は即記録、以後 spacing_m 以上離れるたびに記録、最後の点（停止位置）は必ず記録。"""
    if spacing_m <= 0.0:
        raise ValueError("spacing_m は正でなければならない")
    if not samples:
        return []
    recorded = [samples[0]]
    for sample in samples[1:]:
        last = recorded[-1]
        if math.hypot(sample.x - last.x, sample.y - last.y) >= spacing_m:
            recorded.append(sample)
    if recorded[-1] is not samples[-1]:
        recorded.append(samples[-1])
    return recorded


def samples_to_records(samples: Sequence[PoseSample]) -> list[WaypointRecord]:
    return [
        WaypointRecord(x=sample.x, y=sample.y, yaw=sample.yaw, stamp=sample.stamp)
        for sample in samples
    ]


def trajectory_rows_to_samples(rows: Sequence[TrajectoryRow]) -> list[PoseSample]:
    """trajectory.csv の行を、record_waypoints と同じ間引き（select_recorded_samples）に渡せる形にする。"""
    return [PoseSample(stamp=row.stamp_sec, x=row.x, y=row.y, yaw=row.yaw) for row in rows]


# ---- refine_waypoints の補正 ----

def load_trajectory_csv(path: str) -> list[TrajectoryRow]:
    try:
        with open(path, newline="", encoding="utf-8") as file:
            reader = csv.DictReader(file)
            missing = set(TRAJECTORY_COLUMNS) - set(reader.fieldnames or [])
            if missing:
                raise WaypointFileError(f"trajectory.csv に列が無い: {sorted(missing)}")
            rows = [
                TrajectoryRow(
                    stamp_sec=float(raw["stamp_sec"]),
                    x=float(raw["x"]),
                    y=float(raw["y"]),
                    yaw=float(raw["yaw"]),
                )
                for raw in reader
            ]
    except (OSError, ValueError, TypeError, csv.Error) as error:
        if isinstance(error, WaypointFileError):
            raise
        raise WaypointFileError(f"{path} を読めない: {error}") from error
    if not rows:
        raise WaypointFileError("trajectory.csv にデータ行が無い")
    if any(not math.isfinite(value) for row in rows for value in (row.stamp_sec, row.x, row.y, row.yaw)):
        raise WaypointFileError("trajectory.csv に非有限値がある")
    return sorted(rows, key=lambda row: row.stamp_sec)


def interpolate_trajectory(
    rows: Sequence[TrajectoryRow], stamp: float, max_gap_s: float
) -> TrajectoryRow | None:
    """stamp を挟む 2 行を線形補間（yaw は角度補間）。挟めない・間隔が広いときは None。"""
    stamps = [row.stamp_sec for row in rows]
    if not rows or stamp < stamps[0] or stamp > stamps[-1]:
        return None
    upper_index = bisect.bisect_left(stamps, stamp)
    upper = rows[upper_index]
    if upper.stamp_sec == stamp:
        return upper
    lower = rows[upper_index - 1]
    gap = upper.stamp_sec - lower.stamp_sec
    if gap > max_gap_s:
        return None
    ratio = (stamp - lower.stamp_sec) / gap
    return TrajectoryRow(
        stamp_sec=stamp,
        x=lower.x + (upper.x - lower.x) * ratio,
        y=lower.y + (upper.y - lower.y) * ratio,
        yaw=wrap_angle(lower.yaw + wrap_angle(upper.yaw - lower.yaw) * ratio),
    )


def refine_waypoint(
    record: WaypointRecord,
    rows: Sequence[TrajectoryRow],
    max_correction_m: float,
    max_gap_s: float,
) -> WaypointRecord:
    record = replace(record, flagged=None, correction_m=None)  # 入力の古い結果を引き継がない
    if record.stamp is None:
        return replace(record, flagged=FLAG_NO_TRAJECTORY)
    refined_pose = interpolate_trajectory(rows, record.stamp, max_gap_s)
    if refined_pose is None:
        return replace(record, flagged=FLAG_NO_TRAJECTORY)
    correction = math.hypot(refined_pose.x - record.x, refined_pose.y - record.y)
    if correction > max_correction_m:
        return replace(record, correction_m=correction, flagged=FLAG_LARGE_CORRECTION)
    return replace(record, x=refined_pose.x, y=refined_pose.y, correction_m=correction)


def refine_waypoints(
    records: Sequence[WaypointRecord],
    rows: Sequence[TrajectoryRow],
    max_correction_m: float = 2.0,
    max_gap_s: float = 2.0,
) -> list[WaypointRecord]:
    return [refine_waypoint(record, rows, max_correction_m, max_gap_s) for record in records]


# ---- 書き出し ----

def _fsync_directory(directory: str) -> bool:
    """置き換え（rename）自体をディスクに残す。残せたか、未対応のファイルシステムなら真。"""
    try:
        directory_descriptor = os.open(directory, os.O_RDONLY)
    except OSError as error:
        return error.errno in _DIRECTORY_FSYNC_UNSUPPORTED
    try:
        os.fsync(directory_descriptor)
    except OSError as error:
        return error.errno in _DIRECTORY_FSYNC_UNSUPPORTED
    finally:
        os.close(directory_descriptor)
    return True


def write_yaml_atomically(path: str, document: dict) -> bool:
    """同一ディレクトリの一時ファイルに書き、fsync してから os.replace する。

    中断しても半端なファイルは残らない。電源が切れても、置き換えたファイルが空になる
    ことはなく、置き換え前の内容か新しい内容のどちらかが残る（一時ファイルと
    ディレクトリを fsync するため。Issue #109 のレビュー M-1）。

    戻り値は、置き換えをディスクに残せたことを確かめられたか。`os.replace` の後でディレクトリの
    fsync が失敗したときは、ファイルはもう新しい内容なので例外にせず False を返す
    （「書けたが、電源断で残るかは未確認」。呼び出し側がファイルと状態を食い違わせないため）。
    """
    directory = os.path.dirname(os.path.abspath(path))
    file_descriptor, temporary_path = tempfile.mkstemp(dir=directory, suffix=".tmp")
    try:
        with os.fdopen(file_descriptor, "w", encoding="utf-8") as file:
            yaml.safe_dump(document, file, sort_keys=False)
            file.flush()
            os.fsync(file.fileno())
        os.replace(temporary_path, path)
    except BaseException:
        if os.path.exists(temporary_path):
            os.unlink(temporary_path)
        raise
    return _fsync_directory(directory)


def write_yaml_with_fallback(path: str, document: dict) -> str:
    """path に書けなければ一時ディレクトリへ退避する。実際に書いた場所を返す。"""
    try:
        write_yaml_atomically(path, document)
        return path
    except OSError:
        fallback_directory = tempfile.mkdtemp(prefix="lightnav_waypoints_")
        fallback_path = os.path.join(fallback_directory, os.path.basename(path))
        write_yaml_atomically(fallback_path, document)
        return fallback_path
