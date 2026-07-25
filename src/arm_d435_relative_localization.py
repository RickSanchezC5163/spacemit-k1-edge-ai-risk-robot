"""Pure coordinate helpers for D435-to-arm measured-frame localization."""

from __future__ import annotations

import math
import statistics
from typing import Any, Iterable, Sequence


def validate_arm_relative_geometry(geometry: dict[str, Any]) -> list[str]:
    errors: list[str] = []
    required = (
        "d435_optical_center_height_ground_m",
        "arm_base_bottom_height_ground_m",
        "arm_base_bottom_behind_d435_m",
        "d435_lateral_offset_from_arm_base_m",
    )
    for key in required:
        if not isinstance(geometry.get(key), (int, float)):
            errors.append(f"arm_relative_geometry.{key} must be numeric")
    if geometry.get("assume_camera_level") is not True:
        errors.append("v1 requires assume_camera_level=true")
    return errors


def optical_point_to_arm_base_bottom(
    point_xyz_m: Sequence[float], geometry: dict[str, Any]
) -> tuple[float, float, float]:
    """Convert D435 optical xyz (right, down, forward) into arm measured frame."""
    if len(point_xyz_m) != 3:
        raise ValueError("point_xyz_m must contain x, y, z")
    camera_x_right, camera_y_down, camera_z_forward = (float(v) for v in point_xyz_m)
    forward = float(geometry["arm_base_bottom_behind_d435_m"]) + camera_z_forward
    left = float(geometry["d435_lateral_offset_from_arm_base_m"]) - camera_x_right
    up = (
        float(geometry["d435_optical_center_height_ground_m"])
        - float(geometry["arm_base_bottom_height_ground_m"])
        - camera_y_down
    )
    return forward, left, up


def arm_point_to_ground_height(
    point_arm_xyz_m: Sequence[float], geometry: dict[str, Any]
) -> float:
    return float(geometry["arm_base_bottom_height_ground_m"]) + float(point_arm_xyz_m[2])


def robust_point_summary(points_xyz_m: Iterable[Sequence[float]]) -> dict[str, Any]:
    points = [tuple(float(v) for v in point) for point in points_xyz_m]
    if not points or any(len(point) != 3 for point in points):
        raise ValueError("at least one 3D point is required")
    center = tuple(statistics.median(point[index] for point in points) for index in range(3))
    distances = [math.dist(point, center) for point in points]
    return {
        "center_xyz_m": [round(value, 4) for value in center],
        "sample_count": len(points),
        "max_jitter_m": round(max(distances), 4),
        "median_jitter_m": round(statistics.median(distances), 4),
    }
