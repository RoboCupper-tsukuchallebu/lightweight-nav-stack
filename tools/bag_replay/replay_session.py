#!/usr/bin/env python3
"""Replay a rosbag through localization_node (mapping or localization mode) inside the `replay` image.

Runs, in this order: the static TFs of the bag (re-published, because --start-offset skips them), localization_node
with use_sim_time (configure + activate), optionally foxglove_bridge, `ros2 bag play --clock --rate R --start-offset S`,
then SIGINT to the node so it saves map.pcd / map.yaml / trajectory.csv. Writes into --out:

    map/{map.pcd,map.yaml,trajectory.csv}   saved by the node (mapping mode)
    status.csv, online_path.csv             LocalizationStatus samples and the online map->base_footprint poses (x, y, z, yaw)
    gnss.csv                                --record-gnss-topic: bag_time_ns,latitude,longitude,altitude,status,cov_east,cov_north,cov_up
    summary.json, node.log, play.log        numbers of the run (also printed at the end)
                                            imu_diagnostics: last `localization_node: IMU` of /diagnostics ({key: value}; null when none
                                            arrived or without --imu-topic); missing_topics: asked for (--extra-topic, --record-gnss-topic,
                                            --imu-topic) but not in the bag: not played, a warning is printed
    map_topdown.png                         top-down render (render_map.py), mapping mode only

Normally started through run_replay.sh; see README.md.
"""

import csv
import json
import math
import os
import shutil
import signal
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from lightnav_msgs.msg import LocalizationStatus
from lightnav_msgs.srv import SetInitialPose
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import NavSatFix, PointCloud2
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
import render_map  # noqa: E402
import replay_arguments  # noqa: E402

FORBIDDEN_DOMAIN_IDS = ("42", "43", "44")  # robot, GUI, tests
PLAYED_TOPICS = ("/velodyne_points", "/wheel/odom", "/tf", "/tf_static")
NODE_NAME = "localization_node"
POLL_PERIOD_S = 0.5
SERVICE_TIMEOUT_S = 30.0
FOXGLOVE_START_WAIT_S = 3.0
IDLE_SCAN_WAIT_S = 5.0  # the node counts as drained when no new aligned scan arrived for this long
DRAIN_TIMEOUT_S = 120.0
PLAY_EXIT_GRACE_S = 15.0
GNSS_CSV_HEADER = ["bag_time_ns", "latitude", "longitude", "altitude", "status", "cov_east", "cov_north", "cov_up"]
GNSS_QOS_DEPTH = 100
DIAGNOSTICS_TOPIC = "/diagnostics"
DIAGNOSTICS_QOS_DEPTH = 100
NANOSECONDS_PER_SECOND = 1e9
STATUS_STATE_NAMES = {0: "INITIALIZING", 1: "TRACKING", 2: "GPS_ONLY", 3: "ODOM_ONLY", 4: "LOST", 5: "INPUT_STALE"}


def parse_arguments(argv=None):
    return replay_arguments.parse_arguments(__doc__, argv)


def check_domain():
    domain_id = os.environ.get("ROS_DOMAIN_ID", "")
    if domain_id in FORBIDDEN_DOMAIN_IDS or not domain_id:
        sys.exit(f"ROS_DOMAIN_ID={domain_id!r} is not allowed for a replay (42 robot, 43 GUI, 44 tests); the replay image uses 61")


def find_node_executable():
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(":"):
        candidate = Path(prefix) / "lib" / "lightnav_localization" / "localization_node"
        if candidate.is_file():
            return str(candidate)
    sys.exit("localization_node executable not found under AMENT_PREFIX_PATH")


class BagReadError(RuntimeError):
    """The bag cannot be read: a wrong place, a missing or broken metadata.yaml, or a storage format nothing here can open."""


def read_bag_metadata(bag_directory):
    """The bag's metadata.yaml (rosbag2_py BagMetadata). Raises BagReadError with the place and the reason."""
    import rosbag2_py

    try:
        return rosbag2_py.Info().read_metadata(str(bag_directory), "")
    except Exception as error:  # rosbag2_py raises plain RuntimeError for each of these
        raise BagReadError(f"cannot read the bag {bag_directory} (a rosbag2 directory with metadata.yaml is needed): {error}") from error


def open_bag_reader(bag_directory):
    """A SequentialReader on the bag, in the storage format its metadata.yaml names (storage_identifier; not fixed to mcap)."""
    import rosbag2_py

    storage_identifier = read_bag_metadata(bag_directory).storage_identifier
    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(rosbag2_py.StorageOptions(uri=str(bag_directory), storage_id=storage_identifier),
                    rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    except Exception as error:
        raise BagReadError(f"cannot open the bag {bag_directory} (storage '{storage_identifier}'): {error}") from error
    return reader


def merge_static_transforms(messages):
    """One TFMessage with the newest transform of every (parent, child) pair; None when there are no messages."""
    newest_by_pair = {}
    for message in messages:
        for transform in message.transforms:
            newest_by_pair[(transform.header.frame_id, transform.child_frame_id)] = transform
    if not newest_by_pair:
        return None
    return TFMessage(transforms=list(newest_by_pair.values()))


def read_static_transforms(bag_directory):
    """Every /tf_static message of the bag merged into one (several nodes may publish static TFs), or None.

    Messages after --start-offset are played by `ros2 bag play` again; the duplicates are harmless."""
    import rosbag2_py

    reader = open_bag_reader(bag_directory)
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/tf_static"]))
    messages = []
    while reader.has_next():
        _, serialized, _ = reader.read_next()
        messages.append(deserialize_message(serialized, TFMessage))
    return merge_static_transforms(messages)


def percentile(sorted_values, fraction):
    if not sorted_values:
        return float("nan")
    return sorted_values[min(len(sorted_values) - 1, int(math.ceil(fraction * len(sorted_values))) - 1)]


class Recorder(Node):
    """Collects what the node publishes during the replay. All callbacks run on the executor thread."""

    def __init__(self, republished_static_transforms, record_gnss_topic=None, is_imu_diagnostics_wanted=False):
        super().__init__("bag_replay_session")
        self.status_rows = []
        self.gnss_rows = []
        self.gnss_samples_without_clock = 0
        self.imu_diagnostics = None  # {key: value} of the last `localization_node: IMU` status, None until one arrives
        self.latest_clock_ns = None
        self.online_path_rows = []
        self.delivered_scan_stamps = []
        self.aligned_scan_count = 0
        self.last_aligned_scan_wall_s = time.monotonic()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.static_publisher = self.create_publisher(TFMessage, "/tf_static", latched)
        if republished_static_transforms is not None:
            self.static_publisher.publish(republished_static_transforms)
        self.create_subscription(
            LocalizationStatus, "/lightnav/localization/status",
            self._on_status, QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, "/lightnav/localization/odom", self._on_odom, QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        # raw=True: only the serialized bytes, so counting 1.5 MB scans does not cost a deserialization each.
        self.create_subscription(PointCloud2, "/velodyne_points", self._on_delivered_scan,
                                 QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE), raw=True)
        self.create_subscription(PointCloud2, "/lightnav/localization/aligned_scan", self._on_aligned_scan,
                                 QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)
        self.change_state_client = self.create_client(ChangeState, f"/{NODE_NAME}/change_state")
        self.set_initial_pose_client = self.create_client(SetInitialPose, f"/{NODE_NAME}/set_initial_pose")
        self.save_map_client = self.create_client(Trigger, f"/{NODE_NAME}/save_map")
        # The player's /clock is the bag time of every received GNSS sample (this node itself runs on the wall clock).
        self.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
        if record_gnss_topic:
            self.create_subscription(NavSatFix, record_gnss_topic, self._on_gnss,
                                     QoSProfile(depth=GNSS_QOS_DEPTH, reliability=ReliabilityPolicy.BEST_EFFORT))
        if is_imu_diagnostics_wanted:
            # Best effort matches a reliable and a best-effort publisher alike.
            self.create_subscription(DiagnosticArray, DIAGNOSTICS_TOPIC, self._on_diagnostics,
                                     QoSProfile(depth=DIAGNOSTICS_QOS_DEPTH, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _on_diagnostics(self, message):
        values = replay_arguments.find_diagnostic_values(message.status)
        if values is not None:
            self.imu_diagnostics = values

    def _on_clock(self, message):
        self.latest_clock_ns = message.clock.sec * int(NANOSECONDS_PER_SECOND) + message.clock.nanosec

    def _on_gnss(self, message):
        if self.latest_clock_ns is None:
            self.gnss_samples_without_clock += 1
            return
        covariance = message.position_covariance
        self.gnss_rows.append((self.latest_clock_ns, repr(message.latitude), repr(message.longitude), message.altitude,
                               message.status.status, covariance[0], covariance[4], covariance[8]))

    def _on_status(self, message):
        stamp = message.header.stamp
        self.status_rows.append({
            "stamp_sec": stamp.sec + stamp.nanosec * 1e-9,
            "state": STATUS_STATE_NAMES.get(message.state, str(message.state)),
            "scan_ms": float(message.last_scan_time_ms),
            "match_ms": float(message.last_match_time_ms),
            "lidar_odom_inlier_ratio": float(message.last_lidar_odom_inlier_ratio),
            "odom_only_distance_m": float(message.odom_only_distance_m),
            "last_error": message.last_error,
        })

    def _on_odom(self, message):
        stamp = message.header.stamp
        pose = message.pose.pose
        yaw = math.atan2(2.0 * (pose.orientation.w * pose.orientation.z + pose.orientation.x * pose.orientation.y),
                         1.0 - 2.0 * (pose.orientation.y ** 2 + pose.orientation.z ** 2))
        self.online_path_rows.append((stamp.sec + stamp.nanosec * 1e-9, pose.position.x, pose.position.y, pose.position.z, yaw))

    def _on_delivered_scan(self, serialized):
        # CDR: 4 byte encapsulation header, then header.stamp (int32 sec, uint32 nanosec).
        seconds, nanoseconds = struct.unpack_from("<iI", serialized, 4)
        self.delivered_scan_stamps.append(seconds + nanoseconds * 1e-9)

    def _on_aligned_scan(self, _serialized):
        self.aligned_scan_count += 1
        self.last_aligned_scan_wall_s = time.monotonic()


def change_state(recorder, transition_id):
    if not recorder.change_state_client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_S):
        raise RuntimeError(f"/{NODE_NAME}/change_state is not available")
    request = ChangeState.Request()
    request.transition.id = transition_id
    done = threading.Event()
    future = recorder.change_state_client.call_async(request)
    future.add_done_callback(lambda _: done.set())
    if not done.wait(SERVICE_TIMEOUT_S) or not future.result().success:
        raise RuntimeError(f"lifecycle transition {transition_id} failed (see node.log)")


def call_service(client, request, timeout_s):
    """Calls a service and waits at most timeout_s for the answer. Raises RuntimeError when it is not available or late."""
    if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_S):
        raise RuntimeError(f"{client.srv_name} is not available")
    done = threading.Event()
    future = client.call_async(request)
    future.add_done_callback(lambda _: done.set())
    if not done.wait(timeout_s):
        future.cancel()
        raise RuntimeError(f"{client.srv_name} did not answer within {timeout_s:g} s")
    return future.result()


def request_initial_pose(recorder, x, y, yaw):
    """Sets the initial pose of the active node (frame map, yaw given: covariance[35] = 0). Returns the response."""
    request = SetInitialPose.Request()
    request.pose.header.frame_id = "map"
    request.pose.pose.pose.position.x = x
    request.pose.pose.pose.position.y = y
    request.pose.pose.pose.orientation.z = math.sin(0.5 * yaw)
    request.pose.pose.pose.orientation.w = math.cos(0.5 * yaw)
    return call_service(recorder.set_initial_pose_client, request, SERVICE_TIMEOUT_S)


def read_recorded_topic_names(bag_directory):
    """Names of the topics the bag holds, from its metadata.yaml. Raises BagReadError."""
    return [entry.topic_metadata.name for entry in read_bag_metadata(bag_directory).topics_with_message_count]


def read_bag_start_time_s(bag_directory):
    reader = open_bag_reader(bag_directory)
    return reader.get_metadata().starting_time.nanoseconds / NANOSECONDS_PER_SECOND


def decide_initial_pose(arguments):
    """(x, y, yaw, description of where it came from) for the node, or None when the run gives none.

    --initial-pose-from-trajectory raises replay_arguments.InitialPoseError (before anything is started)."""
    if arguments.initial_pose is not None:
        x, y, yaw = arguments.initial_pose
        return {"x": x, "y": y, "yaw": yaw, "source": "--initial-pose"}
    if arguments.initial_pose_from_trajectory is None:
        return None
    start_time_s = read_bag_start_time_s(arguments.bag) + arguments.start_offset
    rows = replay_arguments.read_trajectory_rows(arguments.initial_pose_from_trajectory)
    pose = replay_arguments.interpolate_initial_pose(rows, start_time_s)
    return {**pose, "source": "--initial-pose-from-trajectory"}


def apply_initial_pose(recorder, initial_pose, session_results):
    """Calls ~/set_initial_pose and records the pose and the answer in session_results. True when it was accepted."""
    record = {key: value for key, value in initial_pose.items()}
    try:
        response = request_initial_pose(recorder, initial_pose["x"], initial_pose["y"], initial_pose["yaw"])
        record.update({"accepted": bool(response.accepted), "message": response.message})
    except RuntimeError as error:
        record.update({"accepted": False, "message": str(error)})
    session_results["initial_pose"] = record
    return record["accepted"]


def call_save_map(recorder, timeout_s, session_results):
    """Calls ~/save_map (after the replay, before the stop) and records success and message. True when it succeeded."""
    started_s = time.monotonic()
    try:
        response = call_service(recorder.save_map_client, Trigger.Request(), timeout_s)
        record = {"success": bool(response.success), "message": response.message}
    except RuntimeError as error:
        record = {"success": False, "message": str(error)}
    record["wall_seconds"] = round(time.monotonic() - started_s, 1)
    session_results["save_map"] = record
    return record["success"]


def start_node(arguments, out_directory, log_file):
    command = [
        find_node_executable(), "--ros-args",
        "--params-file", str(arguments.params_file),
        "-p", "use_sim_time:=true",
        "-p", f"mode:={arguments.mode}",
        "-p", f"map_output_dir:={out_directory / 'map'}",
        "-p", f"status_rate_hz:={arguments.status_rate_hz}",
    ]
    if arguments.map_file:
        command += ["-p", f"map_file:={arguments.map_file}"]
    if arguments.map_yaml:
        command += ["-p", f"map_yaml:={arguments.map_yaml}"]
    # The IMU and the initial pose search values first, so that an explicit --node-param for them still wins.
    for extra in [*replay_arguments.imu_node_parameters(arguments.imu_topic),
                  *replay_arguments.initial_pose_search_node_parameters(arguments), *arguments.node_param]:
        command += ["-p", extra]
    return subprocess.Popen(command, stdout=log_file, stderr=subprocess.STDOUT)


def start_foxglove(arguments, log_file):
    command = ["ros2", "run", "foxglove_bridge", "foxglove_bridge", "--ros-args",
               "-p", f"port:={arguments.foxglove_port}", "-p", "address:=0.0.0.0", "-p", "use_sim_time:=true"]
    process = subprocess.Popen(command, stdout=log_file, stderr=subprocess.STDOUT)
    time.sleep(FOXGLOVE_START_WAIT_S)
    if process.poll() is not None:
        raise RuntimeError("foxglove_bridge exited at start (see foxglove.log)")
    return process


def start_player(arguments, topics, log_file):
    command = ["ros2", "bag", "play", str(arguments.bag), "--clock", "100", "--rate", str(arguments.rate),
               "--start-offset", str(arguments.start_offset), "--read-ahead-queue-size", "2000",
               "--disable-keyboard-controls", "--topics", *topics]
    if arguments.duration > 0.0:
        command += ["--playback-duration", str(arguments.duration)]
    return subprocess.Popen(command, stdout=log_file, stderr=subprocess.STDOUT)


def wait_until_node_is_drained(recorder, node_process):
    """The player only publishes; the node may still hold queued scans. Wait until aligned scans stop arriving."""
    deadline = time.monotonic() + DRAIN_TIMEOUT_S
    while time.monotonic() < deadline and node_process.poll() is None:
        if time.monotonic() - recorder.last_aligned_scan_wall_s > IDLE_SCAN_WAIT_S:
            return
        time.sleep(POLL_PERIOD_S)


def stop_process(process, timeout_s):
    if process.poll() is not None:
        return process.returncode
    process.send_signal(signal.SIGINT)
    try:
        return process.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        process.kill()
        return process.wait()


def write_csv(path, header, rows):
    with path.open("w", newline="") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(header)
        writer.writerows(rows)


def summarize(arguments, recorder, wall_seconds, node_exit_code, out_directory):
    scan_samples = sorted(row["scan_ms"] for row in recorder.status_rows if row["state"] != "INITIALIZING" and row["scan_ms"] > 0.0)
    states = {}
    for row in recorder.status_rows:
        states[row["state"]] = states.get(row["state"], 0) + 1
    errors = sorted({row["last_error"] for row in recorder.status_rows if row["last_error"]})
    delivered = len(recorder.delivered_scan_stamps)
    summary = {
        "mode": arguments.mode, "rate": arguments.rate, "start_offset_s": arguments.start_offset,
        "duration_s": arguments.duration, "wall_seconds": round(wall_seconds, 1), "node_exit_code": node_exit_code,
        "scans_delivered_to_session": delivered,
        "aligned_scans_published": recorder.aligned_scan_count,
        # The node starts the localizer after the first scans; the difference also holds those start-up scans and
        # best-effort losses of the aligned_scan topic itself, so read it as an upper bound of dropped scans.
        "scans_without_aligned_scan_upper_bound": delivered - recorder.aligned_scan_count,
        "scan_ms_p50": percentile(scan_samples, 0.5), "scan_ms_p95": percentile(scan_samples, 0.95),
        "scan_ms_max": scan_samples[-1] if scan_samples else float("nan"),
        "status_states": states, "last_errors": errors[-5:],
        # Whether the node searched around the initial pose that was put (None without an initial pose): a replay with the
        # search on can start from another pose than the one given, so the evaluations of the two are not comparable.
        "initial_pose_search_enabled": replay_arguments.initial_pose_search_enabled(arguments),
    }
    map_directory = out_directory / "map"
    if arguments.mode == "mapping" and (map_directory / "map.pcd").is_file() and (map_directory / "trajectory.csv").is_file():
        points = render_map.read_pcd_points(map_directory / "map.pcd")
        trajectory_xy = render_map.read_trajectory(map_directory / "trajectory.csv")
        summary.update(render_map.compute_statistics(points, trajectory_xy))
        png_path = out_directory / "map_topdown.png"
        render_map.render_png(points, trajectory_xy, png_path, 0.05, title=f"rate {arguments.rate:g}x, offset {arguments.start_offset:g} s")
        summary["png"] = str(png_path)
    elif arguments.mode == "mapping":
        summary["map_saved"] = False
    return summary


def main():
    arguments = parse_arguments()
    check_domain()
    out_directory = arguments.out
    (out_directory / "map").mkdir(parents=True, exist_ok=True)
    try:
        # Always read, also without --imu-topic: only topics the bag holds are asked of `ros2 bag play` (Issue #92 §5).
        recorded_topic_names = read_recorded_topic_names(arguments.bag)
        initial_pose = decide_initial_pose(arguments)
        static_transforms = read_static_transforms(arguments.bag) if arguments.start_offset > 0.0 else None
    except BagReadError as error:
        sys.exit(f"bag: {error}")
    except replay_arguments.InitialPoseError as error:
        sys.exit(f"initial pose: {error}")
    topics_to_play, missing_topics = replay_arguments.split_by_recorded_topics(
        PLAYED_TOPICS, arguments.extra_topic, arguments.record_gnss_topic, arguments.imu_topic, recorded_topic_names)
    for topic in missing_topics:
        print(f"warning: the bag has no topic {topic}; it is not played", file=sys.stderr)
    if arguments.start_offset > 0.0 and static_transforms is None:
        print("warning: the bag has no /tf_static message; the lidar extrinsic will not be found", file=sys.stderr)

    rclpy.init()
    recorder = Recorder(static_transforms, arguments.record_gnss_topic, is_imu_diagnostics_wanted=bool(arguments.imu_topic))
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(recorder)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    processes = []
    log_files = []
    node_exit_code = None
    session_results = {}  # what the session itself did (initial pose, save_map call); goes into summary.json
    is_session_failed = False
    started_wall_s = time.monotonic()
    try:
        node_log = (out_directory / "node.log").open("w")
        log_files.append(node_log)
        node_process = start_node(arguments, out_directory, node_log)
        processes.append(node_process)
        change_state(recorder, Transition.TRANSITION_CONFIGURE)
        change_state(recorder, Transition.TRANSITION_ACTIVATE)
        if arguments.foxglove:
            foxglove_log = (out_directory / "foxglove.log").open("w")
            log_files.append(foxglove_log)
            processes.append(start_foxglove(arguments, foxglove_log))
            print(f"foxglove_bridge: ws://<this machine>:{arguments.foxglove_port}", flush=True)

        is_initial_pose_accepted = True
        if initial_pose is not None:
            is_initial_pose_accepted = apply_initial_pose(recorder, initial_pose, session_results)
        if not is_initial_pose_accepted:
            is_session_failed = True
            print(f"initial pose was not accepted: {session_results['initial_pose']['message']}; the replay is not started", file=sys.stderr)
        else:
            play_log = (out_directory / "play.log").open("w")
            log_files.append(play_log)
            player = start_player(arguments, topics_to_play, play_log)
            processes.append(player)
            play_status = player.wait()
            print(f"ros2 bag play finished with exit code {play_status}", flush=True)
            wait_until_node_is_drained(recorder, node_process)
            if arguments.hold_seconds > 0.0:
                print(f"holding {arguments.hold_seconds:g} s before the save (inspect in Foxglove)", flush=True)
                time.sleep(arguments.hold_seconds)
            if arguments.save_map_service:
                is_session_failed = not call_save_map(recorder, arguments.save_timeout, session_results)
        node_exit_code = stop_process(node_process, arguments.save_timeout)
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                stop_process(process, PLAY_EXIT_GRACE_S)
        executor.shutdown()
        recorder.destroy_node()
        rclpy.shutdown()
        for log_file in log_files:
            log_file.close()

    wall_seconds = time.monotonic() - started_wall_s
    write_csv(out_directory / "status.csv", ["stamp_sec", "state", "scan_ms", "match_ms", "lidar_odom_inlier_ratio", "odom_only_distance_m", "last_error"],
              [row.values() for row in recorder.status_rows])
    write_csv(out_directory / "online_path.csv", ["stamp_sec", "x", "y", "z", "yaw"], recorder.online_path_rows)
    if arguments.record_gnss_topic:
        write_csv(out_directory / "gnss.csv", GNSS_CSV_HEADER, recorder.gnss_rows)
    summary = summarize(arguments, recorder, wall_seconds, node_exit_code, out_directory)
    summary.update(session_results)
    summary["imu_diagnostics"] = recorder.imu_diagnostics
    summary["missing_topics"] = missing_topics
    if arguments.record_gnss_topic:
        summary["gnss_samples_recorded"] = len(recorder.gnss_rows)
        summary["gnss_samples_without_clock"] = recorder.gnss_samples_without_clock  # received before the first /clock: dropped
    (out_directory / "summary.json").write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n")
    print(json.dumps(summary, indent=2, sort_keys=True))
    return 0 if node_exit_code == 0 and not is_session_failed else 1


if __name__ == "__main__":
    sys.exit(main())
