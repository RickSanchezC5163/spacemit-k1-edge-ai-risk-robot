#!/usr/bin/env python3
"""Publish D435 blockage localization as live RViz markers.

Perception-only: no cmd_vel, MoveIt goal, joint command, or serial write.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.arm_d435_relative_localization import optical_point_to_arm_base_bottom
from tools.arm_wrist_vision_common import make_detector, select_target_detection
from tools.run_d435_arm_relative_block_localizer import localize_detection


def median_point(points: deque[tuple[float, float, float]]) -> tuple[float, float, float]:
    array = np.asarray(points, dtype=np.float64)
    return tuple(float(value) for value in np.median(array, axis=0))


def measured_point_to_rviz(
    point: tuple[float, float, float],
    calibration_offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> tuple[float, float, float]:
    """Map physical forward/left/up into this URDF's red/green/blue axes."""
    forward, left, up = point
    return (
        -left + calibration_offset[0],
        forward + calibration_offset[1],
        up + calibration_offset[2],
    )


def make_marker(marker_type: int, marker_id: int, frame_id: str, stamp, namespace: str):
    from visualization_msgs.msg import Marker

    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.ns = namespace
    marker.id = marker_id
    marker.type = marker_type
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    return marker


def publish_delete_all(publisher, frame_id: str, stamp) -> None:
    from visualization_msgs.msg import Marker, MarkerArray

    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.action = Marker.DELETEALL
    publisher.publish(MarkerArray(markers=[marker]))


def main() -> int:
    import cv2
    import pyrealsense2 as rs
    import rclpy
    from geometry_msgs.msg import Point, PointStamped
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from shape_msgs.msg import SolidPrimitive
    from visualization_msgs.msg import Marker, MarkerArray

    config_path = ROOT / "configs" / "arm_d435_visual_servo_config.json"
    config = json.loads(config_path.read_text(encoding="utf-8"))
    if os.environ.get("ARM_D435_PROVIDER"):
        config["detector"]["provider"] = os.environ["ARM_D435_PROVIDER"]
    if os.environ.get("ARM_D435_DISPLAY") is not None:
        config.setdefault("display", {})["enabled"] = os.environ[
            "ARM_D435_DISPLAY"
        ].lower() in {"1", "true", "yes", "on"}
    streams = config["realsense"]
    depth_config = config["depth_localization"]
    geometry = config["arm_relative_geometry"]
    object_model = config["object_model"]
    rviz = config["rviz"]
    display = config.get("display", {})
    frame_id = str(rviz["frame_id"])
    calibration_offset = tuple(
        float(value) for value in rviz.get("coordinate_calibration_offset_m", [0.0, 0.0, 0.0])
    )

    rclpy.init()
    node = rclpy.create_node("d435_block_rviz_tracker")
    marker_qos = QoSProfile(depth=1)
    marker_qos.reliability = ReliabilityPolicy.RELIABLE
    marker_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    marker_publisher = node.create_publisher(MarkerArray, str(rviz["marker_topic"]), marker_qos)
    point_publisher = node.create_publisher(PointStamped, str(rviz["point_topic"]), 10)
    status_publisher = node.create_publisher(String, str(rviz["status_topic"]), 10)
    collision_publisher = node.create_publisher(CollisionObject, "/collision_object", 10)

    detector = make_detector(config["detector"], ROOT)
    window_enabled = bool(display.get("enabled", False))
    window_name = str(display.get("window_name", "D435 YOLO blockage tracking"))
    if window_enabled:
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(
            window_name,
            int(display.get("width", 960)),
            int(display.get("height", 540)),
        )
    pipeline = rs.pipeline()
    rs_config = rs.config()
    if streams.get("serial"):
        rs_config.enable_device(str(streams["serial"]))
    rs_config.enable_stream(
        rs.stream.color,
        int(streams["color_width"]),
        int(streams["color_height"]),
        rs.format.bgr8,
        int(streams["fps"]),
    )
    rs_config.enable_stream(
        rs.stream.depth,
        int(streams["depth_width"]),
        int(streams["depth_height"]),
        rs.format.z16,
        int(streams["fps"]),
    )
    profile = pipeline.start(rs_config)
    depth_scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
    align = rs.align(rs.stream.color)
    filter_points: deque[tuple[float, float, float]] = deque(maxlen=int(rviz["filter_window"]))
    trail: deque[tuple[float, float, float]] = deque(maxlen=int(rviz["trail_max_points"]))
    lost_frames = 0
    last_center: tuple[float, float, float] | None = None
    last_surface: tuple[float, float, float] | None = None
    last_confidence = 0.0
    dimensions = [float(value) for value in object_model["dimensions_arm_xyz_m"]]
    previous_frame_time = time.perf_counter()
    display_fps = 0.0
    web_dir = Path(
        os.environ.get("ARM_D435_WEB_DIR", ROOT / "outputs" / "k1_yolo_web")
    )
    web_dir.mkdir(parents=True, exist_ok=True)

    def show_yolo(frame, depth_m, detections, selected, reason: str) -> bool:
        nonlocal previous_frame_time, display_fps
        now = time.perf_counter()
        instant_fps = 1.0 / max(1e-6, now - previous_frame_time)
        previous_frame_time = now
        display_fps = instant_fps if display_fps <= 0.0 else 0.85 * display_fps + 0.15 * instant_fps
        overlay = frame.copy()
        depth_overlay = None
        if bool(display.get("show_aligned_depth", True)):
            depth_min = float(display.get("depth_display_min_m", 0.15))
            depth_max = float(display.get("depth_display_max_m", 1.2))
            valid = np.isfinite(depth_m) & (depth_m >= depth_min) & (depth_m <= depth_max)
            normalized = np.zeros(depth_m.shape, dtype=np.uint8)
            normalized[valid] = np.clip(
                (depth_max - depth_m[valid]) * 255.0 / max(1e-6, depth_max - depth_min),
                0,
                255,
            ).astype(np.uint8)
            depth_overlay = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
            depth_overlay[~valid] = 0
        for detection in detections:
            x, y, width, height = [int(round(value)) for value in detection["bbox_xywh"]]
            accepted = detection is selected
            color = (0, 220, 0) if accepted else (0, 165, 255)
            cv2.rectangle(overlay, (x, y), (x + width, y + height), color, 2)
            if depth_overlay is not None:
                cv2.rectangle(depth_overlay, (x, y), (x + width, y + height), color, 2)
            label = f"{detection['class_name']} {float(detection['confidence']):.2f}"
            cv2.putText(
                overlay,
                label,
                (x, max(22, y - 7)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                color,
                2,
                cv2.LINE_AA,
            )
            if depth_overlay is not None:
                cv2.putText(
                    depth_overlay,
                    label,
                    (x, max(22, y - 7)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    color,
                    2,
                    cv2.LINE_AA,
                )
        latency_ms = getattr(detector, "last_latency_ms", None)
        infer_fps = 0.0 if not latency_ms else 1000.0 / max(1e-6, float(latency_ms))
        providers = ",".join(getattr(detector, "active_providers", []))
        header = (
            f"YOLO det={len(detections)}  infer={infer_fps:.1f} FPS  "
            f"loop={display_fps:.1f} FPS  {providers}"
        )
        cv2.rectangle(overlay, (0, 0), (overlay.shape[1], 64), (20, 20, 20), -1)
        cv2.putText(overlay, header, (12, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 255), 2)
        cv2.putText(
            overlay,
            f"state={reason}  conf>={config['detector']['confidence_min']:.2f}  q/ESC: close tracker",
            (12, 53),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (235, 235, 235),
            1,
        )
        cv2.putText(overlay, "RGB", (overlay.shape[1] - 70, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        if depth_overlay is not None:
            cv2.rectangle(depth_overlay, (0, 0), (depth_overlay.shape[1], 64), (20, 20, 20), -1)
            cv2.putText(
                depth_overlay,
                f"ALIGNED DEPTH {depth_min:.2f}-{depth_max:.2f} m",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (255, 255, 255),
                2,
            )
            cv2.putText(
                depth_overlay,
                "near=red/yellow  far=blue",
                (12, 53),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                (230, 230, 230),
                1,
            )
            display_frame = np.hstack((overlay, depth_overlay))
        else:
            display_frame = overlay
        cv2.imwrite(str(web_dir / "latest_overlay.jpg"), display_frame)
        status = {
            "updated_unix_s": round(time.time(), 3),
            "state": reason,
            "detection_count": len(detections),
            "selected_confidence": (
                None if selected is None else round(float(selected["confidence"]), 4)
            ),
            "infer_fps": round(infer_fps, 3),
            "loop_fps": round(display_fps, 3),
            "providers": getattr(detector, "active_providers", []),
        }
        temporary = web_dir / "status.json.tmp"
        temporary.write_text(json.dumps(status, ensure_ascii=False), encoding="utf-8")
        temporary.replace(web_dir / "status.json")
        if not window_enabled:
            return True
        cv2.imshow(window_name, display_frame)
        return (cv2.waitKey(1) & 0xFF) not in (ord("q"), 27)

    def publish_collision_object(center, remove: bool = False) -> None:
        collision = CollisionObject()
        collision.header.frame_id = frame_id
        collision.header.stamp = node.get_clock().now().to_msg()
        collision.id = "detected_blockage_50x30x30mm"
        if remove:
            collision.operation = CollisionObject.REMOVE
        else:
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = dimensions
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = center
            pose.orientation.w = 1.0
            collision.primitives = [primitive]
            collision.primitive_poses = [pose]
            collision.operation = CollisionObject.ADD
        collision_publisher.publish(collision)

    def publish_markers(center, surface, confidence: float, held: bool = False) -> None:
        now = node.get_clock().now().to_msg()
        markers = MarkerArray()

        box = make_marker(Marker.CUBE, 0, frame_id, now, "detected_block")
        box.pose.position.x, box.pose.position.y, box.pose.position.z = center
        box.scale.x, box.scale.y, box.scale.z = dimensions
        if held:
            box.color.r, box.color.g, box.color.b, box.color.a = 0.5, 0.5, 0.5, 0.35
        else:
            box.color.r, box.color.g, box.color.b, box.color.a = 0.1, 0.55, 1.0, 0.85
        markers.markers.append(box)

        measured = make_marker(Marker.SPHERE, 1, frame_id, now, "detected_block")
        measured.pose.position.x, measured.pose.position.y, measured.pose.position.z = surface
        measured.scale.x = measured.scale.y = measured.scale.z = 0.012
        measured.color.r, measured.color.g, measured.color.b, measured.color.a = 1.0, 0.85, 0.0, 0.95
        markers.markers.append(measured)

        text = make_marker(Marker.TEXT_VIEW_FACING, 2, frame_id, now, "detected_block")
        text.pose.position.x = center[0]
        text.pose.position.y = center[1]
        text.pose.position.z = center[2] + dimensions[2] / 2.0 + 0.035
        text.scale.z = 0.025
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        state = "HOLD/OCCLUDED" if held else "TRACKED"
        text.text = (
            f"blockage {state} conf={confidence:.2f}\n"
            f"x={center[0]:.3f} y={center[1]:.3f} z={center[2]:.3f} m"
        )
        markers.markers.append(text)

        ray = make_marker(Marker.LINE_LIST, 3, frame_id, now, "detected_block")
        ray.scale.x = 0.003
        ray.color.r, ray.color.g, ray.color.b, ray.color.a = 1.0, 0.75, 0.0, 0.8
        ray.points = [Point(x=0.0, y=0.0, z=0.0), Point(x=center[0], y=center[1], z=center[2])]
        markers.markers.append(ray)

        path = make_marker(Marker.LINE_STRIP, 4, frame_id, now, "detected_block")
        path.scale.x = 0.004
        path.color.r, path.color.g, path.color.b, path.color.a = 0.2, 1.0, 0.35, 0.9
        path.points = [Point(x=x, y=y, z=z) for x, y, z in trail]
        markers.markers.append(path)
        marker_publisher.publish(markers)
        publish_collision_object(center)

        point = PointStamped()
        point.header.frame_id = frame_id
        point.header.stamp = now
        point.point.x, point.point.y, point.point.z = center
        point_publisher.publish(point)
        status_publisher.publish(
            String(
                data=json.dumps(
                    {
                        "status": state,
                        "confidence": round(confidence, 4),
                        "center_xyz_m": [round(value, 4) for value in center],
                        "frame_id": frame_id,
                        "hardware_commands_sent": False,
                    }
                )
            )
        )

    try:
        for _ in range(15):
            align.process(pipeline.wait_for_frames(5000))
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            frames = align.process(pipeline.wait_for_frames(5000))
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                continue
            frame = np.asanyarray(color_frame.get_data())
            depth_m = np.asanyarray(depth_frame.get_data()).astype(np.float32) * depth_scale
            detections = detector.detect(frame)
            selected, reason = select_target_detection(detections, config["detector"])
            if not show_yolo(frame, depth_m, detections, selected, reason):
                break
            if selected is None:
                lost_frames += 1
            else:
                try:
                    localized = localize_detection(
                        depth_m,
                        list(selected["bbox_xywh"]),
                        depth_frame.profile.as_video_stream_profile().intrinsics,
                        depth_config,
                    )
                    surface = optical_point_to_arm_base_bottom(
                        localized["camera_optical_xyz_m"], geometry
                    )
                    # Depth observes the front/top surface. The known box model
                    # supplies its center while it remains upright on the ground.
                    center = (
                        surface[0] + float(object_model["front_surface_to_center_m"]),
                        surface[1],
                        -float(geometry["arm_base_bottom_height_ground_m"]) + dimensions[2] / 2.0,
                    )
                    filter_points.append(center)
                    measured_center = median_point(filter_points)
                    center = measured_point_to_rviz(measured_center, calibration_offset)
                    surface_rviz = measured_point_to_rviz(surface, calibration_offset)
                    last_surface = surface_rviz
                    last_center = center
                    last_confidence = float(selected["confidence"])
                    lost_frames = 0
                    if not trail or math.dist(trail[-1], center) >= float(rviz["trail_min_step_m"]):
                        trail.append(center)
                    publish_markers(center, surface_rviz, last_confidence)
                    continue
                except RuntimeError as exc:
                    reason = str(exc)
                    lost_frames += 1

            if last_center is not None and last_surface is not None and lost_frames <= int(rviz["lost_hold_frames"]):
                publish_markers(last_center, last_surface, last_confidence, held=True)
            else:
                publish_delete_all(marker_publisher, frame_id, node.get_clock().now().to_msg())
                publish_collision_object((0.0, 0.0, 0.0), remove=True)
            status_publisher.publish(
                String(data=json.dumps({"status": "LOST", "reason": reason, "lost_frames": lost_frames}))
            )
    finally:
        pipeline.stop()
        if window_enabled:
            cv2.destroyWindow(window_name)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
