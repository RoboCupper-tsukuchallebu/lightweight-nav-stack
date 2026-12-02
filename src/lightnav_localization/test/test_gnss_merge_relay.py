"""docker/config/gnss_merge_relay.py publishes /gnss/merged, the gps_topic of robot.yaml (user decision 2026-11-30).

The script lives outside any ROS package (compose mounts it into the runtime image), so it is loaded from its path.
The node is created for real; only its publisher is replaced by a recorder, and the callbacks are called directly with
stamped messages, so the switching runs on header stamps like it does under bag replay.
"""

import importlib.util
from pathlib import Path

import pytest
import rclpy
import yaml
from sensor_msgs.msg import NavSatFix, NavSatStatus

# <repository>/src/lightnav_localization/test/<this file>
DOCKER_CONFIG_PATH = Path(__file__).resolve().parents[3] / "docker" / "config"
RELAY_SCRIPT_PATH = DOCKER_CONFIG_PATH / "gnss_merge_relay.py"
ROBOT_PARAMS_PATH = DOCKER_CONFIG_PATH / "robot.yaml"

SINGLE_POINT_STATUS = NavSatStatus.STATUS_FIX  # 0
FLOAT_STATUS = NavSatStatus.STATUS_SBAS_FIX  # 1
FIXED_STATUS = NavSatStatus.STATUS_GBAS_FIX  # 2
NO_FIX_STATUS = NavSatStatus.STATUS_NO_FIX  # -1

BASE_LATITUDE_DEG = 10.0
LATITUDE_STEP_DEG = 0.001
FIRST_STAMP_S = 100.0
COORDINATE_TOLERANCE_DEG = 1e-9


def load_relay_module():
    spec = importlib.util.spec_from_file_location("gnss_merge_relay", RELAY_SCRIPT_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


relay_module = load_relay_module()


class RecordingPublisher:
    def __init__(self):
        self.published = []

    def publish(self, message):
        self.published.append(message)


@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def relay(ros_context):
    node = relay_module.GnssMergeRelay()
    node.blend_seconds = 0.0
    node.publisher = RecordingPublisher()
    yield node
    node.destroy_node()


def build_fix(stamp_seconds, status, latitude_deg=BASE_LATITUDE_DEG):
    message = NavSatFix()
    message.header.stamp.sec = int(stamp_seconds)
    message.header.stamp.nanosec = round((stamp_seconds - int(stamp_seconds)) * 1e9)
    message.header.frame_id = "gnss"
    message.status.status = status
    message.latitude = latitude_deg
    message.longitude = 20.0
    return message


def test_output_topic_is_the_gps_topic_of_robot_yaml():
    with ROBOT_PARAMS_PATH.open() as params_file:
        gps_topic = yaml.safe_load(params_file)["localization_node"]["ros__parameters"]["gps_topic"]
    assert relay_module.OUTPUT_TOPIC == gps_topic == "/gnss/merged"


def test_rtk_without_a_float_or_fixed_solution_is_dropped(relay):
    relay.on_rtk(build_fix(FIRST_STAMP_S, SINGLE_POINT_STATUS))
    relay.on_rtk(build_fix(FIRST_STAMP_S + 1.0, NO_FIX_STATUS))
    assert relay.publisher.published == []
    assert relay.last_rtk_stamp is None


@pytest.mark.parametrize("rtk_status", [FLOAT_STATUS, FIXED_STATUS])
def test_float_and_fixed_rtk_are_forwarded_with_their_status(relay, rtk_status):
    relay.on_rtk(build_fix(FIRST_STAMP_S, rtk_status))
    assert [message.status.status for message in relay.publisher.published] == [rtk_status]


def test_single_point_is_forwarded_while_no_rtk_has_arrived(relay):
    relay.on_single(build_fix(FIRST_STAMP_S, SINGLE_POINT_STATUS))
    assert len(relay.publisher.published) == 1
    assert relay.counts["single"] == 1


def test_single_point_is_dropped_within_the_fallback_time_of_the_last_rtk(relay):
    relay.on_rtk(build_fix(FIRST_STAMP_S, FIXED_STATUS))
    just_before_fallback_s = FIRST_STAMP_S + relay_module.FALLBACK_AFTER_S - 0.5
    relay.on_single(build_fix(just_before_fallback_s, SINGLE_POINT_STATUS))
    assert len(relay.publisher.published) == 1
    assert relay.counts["single"] == 0


def test_single_point_is_forwarded_once_the_fallback_time_has_passed(relay):
    relay.on_rtk(build_fix(FIRST_STAMP_S, FIXED_STATUS))
    exactly_fallback_s = FIRST_STAMP_S + relay_module.FALLBACK_AFTER_S
    relay.on_single(build_fix(exactly_fallback_s, SINGLE_POINT_STATUS))
    assert len(relay.publisher.published) == 2
    assert relay.publisher.published[-1].status.status == SINGLE_POINT_STATUS


def test_rtk_returning_after_a_fallback_is_forwarded_again(relay):
    relay.on_rtk(build_fix(FIRST_STAMP_S, FIXED_STATUS))
    relay.on_single(build_fix(FIRST_STAMP_S + 10.0, SINGLE_POINT_STATUS))
    relay.on_rtk(build_fix(FIRST_STAMP_S + 11.0, FIXED_STATUS))
    assert [message.status.status for message in relay.publisher.published] == [FIXED_STATUS, SINGLE_POINT_STATUS, FIXED_STATUS]


def test_without_blending_a_switch_publishes_the_new_source_unchanged(relay):
    relay.on_rtk(build_fix(FIRST_STAMP_S, FIXED_STATUS, BASE_LATITUDE_DEG))
    relay.on_single(build_fix(FIRST_STAMP_S + 10.0, SINGLE_POINT_STATUS, BASE_LATITUDE_DEG + LATITUDE_STEP_DEG))
    switched = relay.publisher.published[-1]
    assert switched.latitude == pytest.approx(BASE_LATITUDE_DEG + LATITUDE_STEP_DEG, abs=COORDINATE_TOLERANCE_DEG)
    assert relay.counts["switches"] == 0
    assert relay.counts["blended"] == 0


def test_with_blending_a_switch_continues_from_the_last_output_and_fades_to_the_new_source(relay):
    blend_seconds = 60.0
    relay.blend_seconds = blend_seconds
    relay.on_single(build_fix(FIRST_STAMP_S, SINGLE_POINT_STATUS, BASE_LATITUDE_DEG))
    switch_stamp_s = FIRST_STAMP_S + 10.0
    rtk_latitude_deg = BASE_LATITUDE_DEG + LATITUDE_STEP_DEG

    relay.on_rtk(build_fix(switch_stamp_s, FIXED_STATUS, rtk_latitude_deg))
    relay.on_rtk(build_fix(switch_stamp_s + blend_seconds / 2, FIXED_STATUS, rtk_latitude_deg))
    relay.on_rtk(build_fix(switch_stamp_s + blend_seconds, FIXED_STATUS, rtk_latitude_deg))

    at_switch, halfway, finished = relay.publisher.published[1:]
    assert at_switch.latitude == pytest.approx(BASE_LATITUDE_DEG, abs=COORDINATE_TOLERANCE_DEG)
    assert halfway.latitude == pytest.approx(BASE_LATITUDE_DEG + LATITUDE_STEP_DEG / 2, abs=COORDINATE_TOLERANCE_DEG)
    assert finished.latitude == pytest.approx(rtk_latitude_deg, abs=COORDINATE_TOLERANCE_DEG)
    # While blending the fix is weighed as a single-point fix; after it the RTK status is back.
    assert [at_switch.status.status, halfway.status.status, finished.status.status] == [
        SINGLE_POINT_STATUS,
        SINGLE_POINT_STATUS,
        FIXED_STATUS,
    ]
    assert relay.counts["switches"] == 1
    assert relay.counts["blended"] == 2


def test_forwarding_does_not_modify_the_received_message(relay):
    received = build_fix(FIRST_STAMP_S, FIXED_STATUS)
    relay.on_rtk(received)
    assert relay.publisher.published[0] is not received
