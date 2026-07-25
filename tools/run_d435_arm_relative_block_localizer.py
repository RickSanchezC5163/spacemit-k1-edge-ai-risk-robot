#!/usr/bin/env python3
"""Locate one blockage relative to the measured arm-base-bottom frame.

This is perception-only: it starts the D435, runs YOLO, reads aligned depth,
and writes an evidence artifact. It never opens the arm serial port or sends a
ROS, base, or arm command.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.arm_d435_relative_localization import (
    arm_point_to_ground_height,
    optical_point_to_arm_base_bottom,
    robust_point_summary,
    validate_arm_relative_geometry,
)
from src.arm_wrist_visual_servo import bbox_center_xy
from tools.arm_wrist_vision_common import make_detector, select_target_detection


DEFAULT_CONFIG = ROOT / "configs" / "arm_d435_visual_servo_config.json"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "outputs" / "arm_d435_relative_block_localization.json",
    )
    parser.add_argument("--overlay", type=Path, default=ROOT / "outputs" / "arm_d435_relative_block_localization.png")
    return parser.parse_args()


def inner_box(bbox_xywh: list[float], fraction: float, shape: tuple[int, ...]) -> tuple[int, int, int, int]:
    x, y, width, height = (float(value) for value in bbox_xywh)
    width_inner = width * fraction
    height_inner = height * fraction
    x0 = round(x + (width - width_inner) / 2.0)
    y0 = round(y + (height - height_inner) / 2.0)
    x1 = round(x0 + width_inner)
    y1 = round(y0 + height_inner)
    image_height, image_width = shape[:2]
    return (
        max(0, min(image_width - 1, x0)),
        max(0, min(image_height - 1, y0)),
        max(1, min(image_width, x1)),
        max(1, min(image_height, y1)),
    )


def localize_detection(
    depth_m: np.ndarray,
    bbox_xywh: list[float],
    intrinsics: Any,
    config: dict[str, Any],
) -> dict[str, Any]:
    import pyrealsense2 as rs

    x0, y0, x1, y1 = inner_box(
        bbox_xywh, float(config["inner_bbox_fraction"]), depth_m.shape
    )
    roi = depth_m[y0:y1, x0:x1]
    valid_mask = np.isfinite(roi) & (roi >= float(config["min_depth_m"])) & (
        roi <= float(config["max_depth_m"])
    )
    values = roi[valid_mask]
    if values.size < 20:
        raise RuntimeError(f"insufficient valid depth pixels: {values.size}")
    median_depth = float(np.median(values))
    band = float(config["depth_inlier_band_m"])
    inlier_mask = valid_mask & (np.abs(roi - median_depth) <= band)
    rows, cols = np.nonzero(inlier_mask)
    if rows.size < 20:
        raise RuntimeError(f"insufficient depth inliers: {rows.size}")
    u = float(np.median(cols + x0))
    v = float(np.median(rows + y0))
    depth = float(np.median(roi[inlier_mask]))
    point = rs.rs2_deproject_pixel_to_point(intrinsics, [u, v], depth)
    return {
        "bbox_inner_xyxy": [x0, y0, x1, y1],
        "depth_valid_pixel_count": int(values.size),
        "depth_inlier_pixel_count": int(rows.size),
        "pixel_uv": [round(u, 2), round(v, 2)],
        "depth_m": round(depth, 4),
        "camera_optical_xyz_m": [round(float(value), 4) for value in point],
    }


def write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def main() -> int:
    import cv2
    import pyrealsense2 as rs

    args = parse_args()
    config = json.loads(args.config.read_text(encoding="utf-8"))
    geometry = config["arm_relative_geometry"]
    errors = validate_arm_relative_geometry(geometry)
    if errors:
        raise SystemExit("invalid geometry:\n- " + "\n- ".join(errors))
    detector = make_detector(config["detector"], ROOT)
    streams = config["realsense"]
    localization = config["depth_localization"]
    required = int(localization["stable_samples"])

    pipeline = rs.pipeline()
    rs_config = rs.config()
    serial = str(streams.get("serial") or "")
    if serial:
        rs_config.enable_device(serial)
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
    samples: list[dict[str, Any]] = []
    last_frame = None
    last_detection = None
    try:
        for _ in range(15):
            align.process(pipeline.wait_for_frames(5000))
        attempts = 0
        while len(samples) < required and attempts < required * 8:
            attempts += 1
            frames = align.process(pipeline.wait_for_frames(5000))
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                continue
            frame = np.asanyarray(color_frame.get_data())
            depth_m = np.asanyarray(depth_frame.get_data()).astype(np.float32) * depth_scale
            detections = detector.detect(frame)
            selected, reason = select_target_detection(detections, config["detector"])
            if selected is None:
                continue
            try:
                result = localize_detection(
                    depth_m,
                    list(selected["bbox_xywh"]),
                    depth_frame.profile.as_video_stream_profile().intrinsics,
                    localization,
                )
            except RuntimeError:
                continue
            camera_point = result["camera_optical_xyz_m"]
            arm_point = optical_point_to_arm_base_bottom(camera_point, geometry)
            result["arm_base_bottom_xyz_m"] = [round(value, 4) for value in arm_point]
            result["height_above_ground_m"] = round(
                arm_point_to_ground_height(arm_point, geometry), 4
            )
            result["confidence"] = float(selected["confidence"])
            result["detector_reason"] = reason
            samples.append(result)
            last_frame = frame
            last_detection = selected
    finally:
        pipeline.stop()

    if len(samples) < required:
        raise SystemExit(f"localization failed: stable samples {len(samples)} < {required}")
    camera_summary = robust_point_summary(item["camera_optical_xyz_m"] for item in samples)
    arm_summary = robust_point_summary(item["arm_base_bottom_xyz_m"] for item in samples)
    max_jitter = float(localization["max_position_jitter_m"])
    if float(arm_summary["max_jitter_m"]) > max_jitter:
        raise SystemExit(
            f"localization rejected: jitter {arm_summary['max_jitter_m']}m > {max_jitter}m"
        )
    arm_center = arm_summary["center_xyz_m"]
    artifact = {
        "schema_version": "arm_d435_relative_block_localization_v1",
        "created_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "camera_serial": serial,
        "object_class": config["detector"]["target_class"],
        "confidence_median": round(float(np.median([item["confidence"] for item in samples])), 4),
        "camera_optical": camera_summary,
        "arm_base_bottom_measured": arm_summary,
        "height_above_ground_m": round(
            arm_point_to_ground_height(arm_center, geometry), 4
        ),
        "geometry": geometry,
        "last_sample": samples[-1],
        "hardware_commands_sent": False,
        "claim_boundary": [
            "The arm_base_bottom_measured frame uses tape-measure geometry supplied by the operator.",
            "Camera pitch, lateral offset, and MoveIt base_link registration are not yet calibrated.",
            "This result must not trigger arm motion without independent validation.",
        ],
    }
    write_json(args.output, artifact)

    if last_frame is not None and last_detection is not None:
        x, y, width, height = [round(float(v)) for v in last_detection["bbox_xywh"]]
        cv2.rectangle(last_frame, (x, y), (x + width, y + height), (255, 0, 220), 2)
        u, v = (round(value) for value in samples[-1]["pixel_uv"])
        cv2.drawMarker(last_frame, (u, v), (0, 255, 255), cv2.MARKER_CROSS, 28, 2)
        label = (
            f"arm x={arm_center[0]:.3f} y={arm_center[1]:.3f} "
            f"z={arm_center[2]:.3f}m ground_h={artifact['height_above_ground_m']:.3f}m"
        )
        cv2.putText(last_frame, label, (15, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 255), 2)
        args.overlay.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.overlay), last_frame)
    print(json.dumps(artifact, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
