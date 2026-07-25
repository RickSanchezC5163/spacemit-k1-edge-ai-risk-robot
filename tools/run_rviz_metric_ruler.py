#!/usr/bin/env python3
"""Show centimetre XYZ rulers and live arm-tip-to-block distances in RViz."""

from __future__ import annotations

import json
import math

import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


FRAME_ID = "base_link"
TIP_LINK = "link4_tip_link"
MARKER_TOPIC = "/detected_block/markers"
ARM_AXIS_ORIGIN = Point(x=0.03, y=0.0, z=0.0)


def point_distance(a: Point, b: Point) -> float:
    return math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)


class MetricRuler(Node):
    def __init__(self) -> None:
        super().__init__("rviz_metric_ruler")
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.publisher = self.create_publisher(MarkerArray, MARKER_TOPIC, qos)
        self.status_publisher = self.create_publisher(String, "/metric_ruler/status", 10)
        self.create_subscription(PointStamped, "/detected_block/point", self.on_object, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.object_point: Point | None = None
        self.create_timer(0.25, self.publish)

    def on_object(self, msg: PointStamped) -> None:
        self.object_point = Point(x=msg.point.x, y=msg.point.y, z=msg.point.z)

    def base_marker(self, marker_id: int, marker_type: int, namespace: str) -> Marker:
        marker = Marker()
        marker.header.frame_id = FRAME_ID
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.lifetime = Duration(seconds=0.6).to_msg()
        return marker

    def line_list(self, marker_id: int, namespace: str, width: float, color) -> Marker:
        marker = self.base_marker(marker_id, Marker.LINE_LIST, namespace)
        marker.scale.x = width
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        return marker

    def text(self, marker_id: int, namespace: str, point: Point, value: str, color=(1.0, 1.0, 1.0, 1.0), size=0.012) -> Marker:
        marker = self.base_marker(marker_id, Marker.TEXT_VIEW_FACING, namespace)
        marker.pose.position = point
        marker.scale.z = size
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.text = value
        return marker

    def ruler_markers(self) -> list[Marker]:
        markers: list[Marker] = []
        ranges = {
            "X": (-0.30, 0.35, (1.0, 0.12, 0.12, 1.0)),
            "Y": (-0.10, 0.50, (0.12, 1.0, 0.20, 1.0)),
            "Z": (-0.15, 0.45, (0.15, 0.45, 1.0, 1.0)),
        }
        for axis_index, (axis, (low, high, color)) in enumerate(ranges.items()):
            base_id = 1000 + axis_index * 100
            axis_line = self.line_list(base_id, "metric_ruler", 0.0025, color)
            start = {
                "X": Point(x=ARM_AXIS_ORIGIN.x + low),
                "Y": Point(x=ARM_AXIS_ORIGIN.x, y=low),
                "Z": Point(x=ARM_AXIS_ORIGIN.x, z=low),
            }[axis]
            end = {
                "X": Point(x=ARM_AXIS_ORIGIN.x + high),
                "Y": Point(x=ARM_AXIS_ORIGIN.x, y=high),
                "Z": Point(x=ARM_AXIS_ORIGIN.x, z=high),
            }[axis]
            axis_line.points = [start, end]
            markers.append(axis_line)

            minor = self.line_list(base_id + 1, "metric_ruler", 0.001, color)
            major = self.line_list(base_id + 2, "metric_ruler", 0.0018, color)
            first_cm = int(math.ceil(low * 100.0))
            last_cm = int(math.floor(high * 100.0))
            label_index = 0
            for centimetres in range(first_cm, last_cm + 1):
                value = centimetres / 100.0
                is_major = centimetres % 5 == 0
                tick = 0.008 if is_major else 0.004
                lines = major.points if is_major else minor.points
                if axis == "X":
                    x = ARM_AXIS_ORIGIN.x + value
                    lines.extend([Point(x=x, z=-tick), Point(x=x, z=tick)])
                    label_point = Point(x=x, y=-0.018, z=0.012)
                elif axis == "Y":
                    lines.extend([Point(x=ARM_AXIS_ORIGIN.x, y=value, z=-tick), Point(x=ARM_AXIS_ORIGIN.x, y=value, z=tick)])
                    label_point = Point(x=ARM_AXIS_ORIGIN.x - 0.020, y=value, z=0.012)
                else:
                    lines.extend([Point(x=ARM_AXIS_ORIGIN.x - tick, z=value), Point(x=ARM_AXIS_ORIGIN.x + tick, z=value)])
                    label_point = Point(x=ARM_AXIS_ORIGIN.x - 0.025, y=-0.010, z=value)
                if is_major:
                    markers.append(
                        self.text(
                            base_id + 10 + label_index,
                            f"metric_ruler_{axis.lower()}_labels",
                            label_point,
                            f"{centimetres}",
                            color,
                            0.011,
                        )
                    )
                    label_index += 1
            markers.extend([minor, major])
            label_point = {
                "X": Point(x=ARM_AXIS_ORIGIN.x + high + 0.025),
                "Y": Point(x=ARM_AXIS_ORIGIN.x, y=high + 0.025),
                "Z": Point(x=ARM_AXIS_ORIGIN.x, z=high + 0.025),
            }[axis]
            markers.append(self.text(base_id + 90, "metric_ruler_axis", label_point, f"{axis} (cm)", color, 0.018))
        return markers

    def tip_markers(self, tip: Point) -> list[Marker]:
        axis_length = 0.05
        axes = (
            (1500, Point(x=tip.x + axis_length, y=tip.y, z=tip.z), (1.0, 0.12, 0.12, 1.0)),
            (1501, Point(x=tip.x, y=tip.y + axis_length, z=tip.z), (0.12, 1.0, 0.20, 1.0)),
            (1502, Point(x=tip.x, y=tip.y, z=tip.z + axis_length), (0.15, 0.45, 1.0, 1.0)),
        )
        markers: list[Marker] = []
        for marker_id, endpoint, color in axes:
            axis = self.line_list(marker_id, "live_arm_tip_axes", 0.004, color)
            axis.points = [tip, endpoint]
            markers.append(axis)

        sphere = self.base_marker(1503, Marker.SPHERE, "live_arm_tip")
        sphere.pose.position = tip
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.018
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = (1.0, 1.0, 1.0, 0.95)
        label_point = Point(x=tip.x, y=tip.y, z=tip.z + 0.075)
        label = (
            f"LIVE FK TIP\n"
            f"X={tip.x * 100.0:.1f}  Y={tip.y * 100.0:.1f}  Z={tip.z * 100.0:.1f} cm"
        )
        markers.extend(
            [
                sphere,
                self.text(
                    1504,
                    "live_arm_tip",
                    label_point,
                    label,
                    (1.0, 1.0, 1.0, 1.0),
                    0.017,
                ),
            ]
        )
        return markers

    def publish(self) -> None:
        markers = self.ruler_markers()
        try:
            transform = self.tf_buffer.lookup_transform(FRAME_ID, TIP_LINK, rclpy.time.Time())
            tip = Point(
                x=transform.transform.translation.x,
                y=transform.transform.translation.y,
                z=transform.transform.translation.z,
            )
        except TransformException:
            self.publisher.publish(MarkerArray(markers=markers))
            return

        markers.extend(self.tip_markers(tip))
        status = {
            "tip_xyz_cm": [
                round(tip.x * 100.0, 2),
                round(tip.y * 100.0, 2),
                round(tip.z * 100.0, 2),
            ],
            "frame_id": FRAME_ID,
            "tip_link": TIP_LINK,
        }
        if self.object_point is None:
            self.publisher.publish(MarkerArray(markers=markers))
            self.status_publisher.publish(String(data=json.dumps(status)))
            return

        origin = ARM_AXIS_ORIGIN
        tip_distance_m = point_distance(tip, self.object_point)
        base_distance_m = point_distance(origin, self.object_point)

        tip_line = self.line_list(1400, "metric_distance", 0.004, (1.0, 0.85, 0.0, 1.0))
        tip_line.points = [tip, self.object_point]
        base_line = self.line_list(1401, "metric_distance", 0.002, (0.0, 1.0, 1.0, 0.8))
        base_line.points = [origin, self.object_point]
        tip_mid = Point(
            x=(tip.x + self.object_point.x) / 2.0,
            y=(tip.y + self.object_point.y) / 2.0,
            z=(tip.z + self.object_point.z) / 2.0 + 0.025,
        )
        object_label_point = Point(
            x=self.object_point.x,
            y=self.object_point.y,
            z=self.object_point.z + 0.055,
        )
        markers.extend(
            [
                tip_line,
                base_line,
                self.text(1402, "metric_distance", tip_mid, f"TIP -> BLOCK: {tip_distance_m * 100.0:.1f} cm", (1.0, 0.85, 0.0, 1.0), 0.018),
                self.text(
                    1403,
                    "metric_distance",
                    object_label_point,
                    (
                        f"BLOCK rel ARM = ({(self.object_point.x - origin.x) * 100.0:.1f}, "
                        f"{(self.object_point.y - origin.y) * 100.0:.1f}, "
                        f"{(self.object_point.z - origin.z) * 100.0:.1f}) cm\n"
                        f"ARM AXIS -> BLOCK: {base_distance_m * 100.0:.1f} cm"
                    ),
                    (0.0, 1.0, 1.0, 1.0),
                    0.017,
                ),
            ]
        )
        self.publisher.publish(MarkerArray(markers=markers))
        status.update(
            {
                "object_xyz_cm": [
                    round(self.object_point.x * 100.0, 2),
                    round(self.object_point.y * 100.0, 2),
                    round(self.object_point.z * 100.0, 2),
                ],
                "object_relative_arm_axis_xyz_cm": [
                    round((self.object_point.x - origin.x) * 100.0, 2),
                    round((self.object_point.y - origin.y) * 100.0, 2),
                    round((self.object_point.z - origin.z) * 100.0, 2),
                ],
                "tip_to_object_cm": round(tip_distance_m * 100.0, 2),
                "base_to_object_cm": round(base_distance_m * 100.0, 2),
            }
        )
        self.status_publisher.publish(String(data=json.dumps(status)))


def main() -> int:
    rclpy.init()
    node = MetricRuler()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
