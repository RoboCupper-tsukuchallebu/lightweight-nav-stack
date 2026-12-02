"""Publishes one GNSS topic for lightnav: the RTK solution while it is Float/Fix, the receiver's single-point fix otherwise.

lightnav (robot.yaml: gps_topic /gnss/merged, user decision 2026-11-30) listens to this topic only.

A switch between the two sources can make the position jump by several metres. With blend_seconds > 0 the jump is spread
out: the output keeps the offset (previous output minus the new source) and lets it shrink linearly to zero over
blend_seconds. While blending, the fix is published with status 0 (single point), so lightnav weighs it like a
single-point fix (gps_std_m_by_status[0], 15.0 m in robot.yaml) instead of RTK.

/rtk/fix_all with status >= 1 (Float = 1, Fix = 2) counts as RTK. /fix_all (single point, status 0) is used only when no
Float/Fix arrived within FALLBACK_AFTER_S of its header stamp. Header stamps decide, so it works under bag replay.
Output: /gnss/merged (sensor_msgs/NavSatFix).
Parameter blend_seconds: the default is 60.0, but docker/compose.yaml passes 0.0 (no blending: the switch is a plain
switch, and the output keeps the status of the source). 0 is what ran on 2026-11-30.
"""
import copy

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

FALLBACK_AFTER_S = 3.0
OUTPUT_TOPIC = "/gnss/merged"


def stamp_seconds(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


class GnssMergeRelay(Node):
    def __init__(self):
        super().__init__("gnss_merge_relay")
        self.blend_seconds = float(self.declare_parameter("blend_seconds", 60.0).value)
        self.publisher = self.create_publisher(NavSatFix, OUTPUT_TOPIC, 50)
        self.last_rtk_stamp = None
        self.source = None            # "rtk" or "single": the source of the last output
        self.last_output = None       # (latitude, longitude) of the last output
        self.blend_offset = (0.0, 0.0)
        self.blend_start = None
        self.counts = {"rtk": 0, "single": 0, "switches": 0, "blended": 0}
        self.create_subscription(NavSatFix, "/rtk/fix_all", self.on_rtk, 50)
        self.create_subscription(NavSatFix, "/fix_all", self.on_single, 50)
        self.create_timer(30.0, lambda: self.get_logger().info(f"forwarded {self.counts}"))

    def on_rtk(self, message):
        if message.status.status < 1:
            return
        self.last_rtk_stamp = stamp_seconds(message)
        self.counts["rtk"] += 1
        self.forward(message, "rtk")

    def on_single(self, message):
        is_rtk_recent = self.last_rtk_stamp is not None and stamp_seconds(message) - self.last_rtk_stamp < FALLBACK_AFTER_S
        if is_rtk_recent:
            return
        self.counts["single"] += 1
        self.forward(message, "single")

    def forward(self, message, source):
        now = stamp_seconds(message)
        if self.source is not None and source != self.source and self.last_output is not None and self.blend_seconds > 0:
            self.blend_offset = (self.last_output[0] - message.latitude, self.last_output[1] - message.longitude)
            self.blend_start = now
            self.counts["switches"] += 1
            self.get_logger().info(f"switch to {source}: offset spread over {self.blend_seconds:.0f} s")
        self.source = source
        output = copy.deepcopy(message)
        weight = 0.0
        if self.blend_start is not None:
            weight = max(0.0, 1.0 - (now - self.blend_start) / self.blend_seconds)
            if weight == 0.0:
                self.blend_start = None
        if weight > 0.0:
            output.latitude += weight * self.blend_offset[0]
            output.longitude += weight * self.blend_offset[1]
            output.status.status = NavSatStatus.STATUS_FIX  # weigh it like a single-point fix while blending
            self.counts["blended"] += 1
        self.last_output = (output.latitude, output.longitude)
        self.publisher.publish(output)


def main():
    rclpy.init()
    rclpy.spin(GnssMergeRelay())


if __name__ == "__main__":
    main()
