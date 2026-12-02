"""gamepad_waypoints のファイル操作（ROS 非依存）。名前の確保・読み込み・原子的な保存。"""

import errno
import os
from collections.abc import Sequence
from datetime import UTC, datetime

import yaml

from lightnav_mission.waypoint_files import (
    EXPECTED_FRAME_ID,
    WaypointFileError,
    WaypointRecord,
    build_waypoints_document,
    parse_waypoints_document,
    write_yaml_atomically,
)

RECORDED_WITH = "gamepad"
FILE_NAME_PREFIX = "gamepad_"
MAX_NAME_ATTEMPTS = 100


def build_gamepad_document(records: Sequence[WaypointRecord]) -> dict:
    return build_waypoints_document(records, recorded_with=RECORDED_WITH)


def save_records(path: str, records: Sequence[WaypointRecord]) -> bool:
    """0 点でも書く（名前を押さえたファイルを 0 点に戻せるように）。

    戻り値は write_yaml_atomically と同じ（False = 書けたが、ディスクへの確定は未確認）。
    """
    return write_yaml_atomically(path, build_gamepad_document(records))


def claim_new_waypoint_file(directory: str, now: datetime | None = None) -> str:
    """`gamepad_<UTC 日時>.yaml` を O_EXCL で作って名前を押さえ、そのパスを返す。

    同じ秒に別のノードが起動しても同じ名前にならない（衝突したら `_2`、`_3` ... を試す）。
    中身は 0 点の文書。`send_waypoints` は 0 点のファイルを拒む。
    """
    os.makedirs(directory, exist_ok=True)
    moment = (now or datetime.now(UTC)).astimezone(UTC)
    stem = FILE_NAME_PREFIX + moment.strftime("%Y%m%d_%H%M%S")
    for attempt in range(1, MAX_NAME_ATTEMPTS + 1):
        suffix = "" if attempt == 1 else f"_{attempt}"
        path = os.path.join(directory, f"{stem}{suffix}.yaml")
        try:
            file_descriptor = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o644)
        except FileExistsError:
            continue
        with os.fdopen(file_descriptor, "w", encoding="utf-8") as file:
            yaml.safe_dump(build_gamepad_document([]), file, sort_keys=False)
            file.flush()
            os.fsync(file.fileno())
        return path
    raise OSError(errno.EEXIST, f"{directory} に空いている名前が無い（{stem}*.yaml）")


def load_existing_records(path: str) -> tuple[WaypointRecord, ...]:
    """前の起動のファイルを読む。0 点のファイル（名前だけ押さえたもの）も読める。"""
    try:
        with open(path, encoding="utf-8") as file:
            document = yaml.safe_load(file)
    except (OSError, ValueError, yaml.YAMLError) as error:
        raise WaypointFileError(f"{path} を読めない: {error}") from error
    if isinstance(document, dict) and document.get("waypoints") == []:
        if document.get("frame_id", EXPECTED_FRAME_ID) != EXPECTED_FRAME_ID:
            raise WaypointFileError(f"frame_id は {EXPECTED_FRAME_ID} のみ対応: {document['frame_id']!r}")
        return ()
    return tuple(parse_waypoints_document(document))
