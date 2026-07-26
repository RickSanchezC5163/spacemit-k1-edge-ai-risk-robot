#!/usr/bin/env python3
"""Publish the 57-step YOLO blockage as the calibrated MoveIt target point.

This adapter reads the existing integrated risk state. It does not open the
D435, run a second detector, publish cmd_vel, or access the arm serial port.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any, Mapping, Sequence


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.arm_d435_relative_localization import optical_point_to_arm_base_bottom


DEFAULT_CONFIG = ROOT / "configs" / "arm_d435_visual_servo_config.json"


def xyz_values(value: Any) -> tuple[float, float, float]:
    if isinstance(value, Mapping):
        return float(value["x"]), float(value["y"]), float(value["z"])
    if (
        isinstance(value, Sequence)
        and not isinstance(value, (str, bytes))
        and len(value) == 3
    ):
        return tuple(float(item) for item in value)  # type: ignore[return-value]
    raise ValueError("camera point must be an xyz mapping or three-value sequence")


def camera_surface_to_planning_center(
    camera_point: Any,
    config: Mapping[str, Any],
) -> tuple[float, float, float]:
    """Match the field-calibrated point convention used by the RViz tracker."""

    geometry = dict(config["arm_relative_geometry"])
    object_model = dict(config["object_model"])
    rviz = dict(config["rviz"])
    surface = optical_point_to_arm_base_bottom(xyz_values(camera_point), geometry)
    dimensions = tuple(float(value) for value in object_model["dimensions_arm_xyz_m"])
    measured_center = (
        surface[0] + float(object_model["front_surface_to_center_m"]),
        surface[1],
        -float(geometry["arm_base_bottom_height_ground_m"]) + dimensions[2] / 2.0,
    )
    offset = tuple(
        float(value)
        for value in rviz.get("coordinate_calibration_offset_m", (0.0, 0.0, 0.0))
    )
    forward, left, up = measured_center
    return -left + offset[0], forward + offset[1], up + offset[2]


def select_blockage_target(
    state: Mapping[str, Any],
    config: Mapping[str, Any],
    min_confidence: float,
) -> dict[str, Any] | None:
    candidates: list[dict[str, Any]] = []
    for detection in state.get("current_detections") or []:
        if not isinstance(detection, Mapping):
            continue
        if detection.get("class_name") != "blockage":
            continue
        confidence = float(detection.get("confidence") or 0.0)
        if confidence < min_confidence:
            continue
        gate = detection.get("approach_risk_gate") or {}
        if gate and gate.get("allowed") is not True:
            continue
        camera_point = detection.get("camera_point_xyz_m")
        if camera_point is None:
            continue
        try:
            center = camera_surface_to_planning_center(camera_point, config)
        except (KeyError, TypeError, ValueError):
            continue
        if not all(math.isfinite(value) for value in center):
            continue
        candidates.append(
            {
                "class_name": "blockage",
                "confidence": confidence,
                "center_xyz_m": center,
                "camera_point_xyz_m": camera_point,
            }
        )
    return max(candidates, key=lambda item: item["confidence"], default=None)


def atomic_write_json(path: Path, payload: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, path)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--risk-state", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--point-topic", default="/detected_block/point")
    parser.add_argument("--health-json", type=Path)
    parser.add_argument("--rate-hz", type=float, default=10.0)
    parser.add_argument("--max-state-age-s", type=float, default=1.5)
    parser.add_argument("--min-confidence", type=float, default=0.15)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if not 1.0 <= args.rate_hz <= 30.0:
        raise SystemExit("rate-hz must be within 1..30")

    import rclpy
    from geometry_msgs.msg import PointStamped

    config = json.loads(args.config.read_text(encoding="utf-8"))
    frame_id = str(config["rviz"]["frame_id"])
    health_path = args.health_json or args.risk_state.with_name(
        "arm_target_health.json"
    )
    rclpy.init()
    node = rclpy.create_node("k1_arm_target_from_risk_state")
    publisher = node.create_publisher(PointStamped, args.point_topic, 10)
    period = 1.0 / args.rate_hz
    last_health = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            now = time.time()
            target = None
            reason = "risk_state_missing"
            state_age = None
            try:
                state_age = max(0.0, now - args.risk_state.stat().st_mtime)
                if state_age > args.max_state_age_s:
                    reason = "risk_state_stale"
                else:
                    state = json.loads(args.risk_state.read_text(encoding="utf-8"))
                    target = select_blockage_target(state, config, args.min_confidence)
                    reason = (
                        "tracked" if target is not None else "blockage_target_missing"
                    )
            except (OSError, json.JSONDecodeError, TypeError, ValueError) as exc:
                reason = f"risk_state_error:{exc}"

            if target is not None:
                message = PointStamped()
                message.header.frame_id = frame_id
                message.header.stamp = node.get_clock().now().to_msg()
                message.point.x, message.point.y, message.point.z = target[
                    "center_xyz_m"
                ]
                publisher.publish(message)

            if now - last_health >= 0.5:
                atomic_write_json(
                    health_path,
                    {
                        "updated_unix_s": round(now, 3),
                        "state": reason,
                        "risk_state_age_s": (
                            None if state_age is None else round(state_age, 3)
                        ),
                        "point_topic": args.point_topic,
                        "frame_id": frame_id,
                        "target": target,
                        "opens_camera": False,
                        "runs_inference": False,
                        "opens_arm_serial": False,
                    },
                )
                last_health = now
            time.sleep(period)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
