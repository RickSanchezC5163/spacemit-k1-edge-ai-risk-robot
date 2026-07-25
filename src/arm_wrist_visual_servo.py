"""Pure helpers for fixed-pose wrist-camera block alignment.

This module performs no camera, ROS, or serial I/O.  The image target is the
pixel where an object must appear for the gripper TCP to be aligned at one
specific observation pose and working plane; it is intentionally not assumed
to be the optical image center.
"""

from __future__ import annotations

import math
import statistics
from collections import deque
from dataclasses import dataclass
from typing import Any, Iterable, Sequence


SCHEMA_VERSION = "arm_wrist_visual_servo_v1"


def validate_visual_servo_config(config: dict[str, Any]) -> list[str]:
    errors: list[str] = []
    if config.get("schema_version") != SCHEMA_VERSION:
        errors.append(f"schema_version must be {SCHEMA_VERSION}")

    camera = config.get("camera") or {}
    for key in ("width", "height", "fps"):
        if not isinstance(camera.get(key), int) or int(camera[key]) <= 0:
            errors.append(f"camera.{key} must be a positive integer")
    if camera.get("device") in (None, ""):
        errors.append("camera.device is required")

    pose = config.get("observation_pose") or {}
    joints = pose.get("joint_positions") or {}
    for name in ("j1", "j2", "j3", "j4"):
        if not isinstance(joints.get(name), (int, float)):
            errors.append(f"observation_pose.joint_positions.{name} must be numeric")
    if pose.get("j4_locked") is not True:
        errors.append("observation_pose.j4_locked must remain true")

    target = config.get("tcp_target_pixel") or {}
    if target.get("calibrated") is True:
        width = int(camera.get("width", 0))
        height = int(camera.get("height", 0))
        u = target.get("u")
        v = target.get("v")
        if not isinstance(u, (int, float)) or not 0 <= float(u) < width:
            errors.append("tcp_target_pixel.u must be inside the configured image")
        if not isinstance(v, (int, float)) or not 0 <= float(v) < height:
            errors.append("tcp_target_pixel.v must be inside the configured image")
        if target.get("image_width") != width or target.get("image_height") != height:
            errors.append("tcp_target_pixel resolution must match camera resolution")

    tracking = config.get("tracking") or {}
    if not isinstance(tracking.get("stable_frames_required"), int) or int(
        tracking.get("stable_frames_required", 0)
    ) <= 0:
        errors.append("tracking.stable_frames_required must be positive")
    for key in ("max_center_jitter_px", "deadband_u_px", "deadband_v_px"):
        if not isinstance(tracking.get(key), (int, float)) or float(tracking[key]) < 0:
            errors.append(f"tracking.{key} must be non-negative")

    jacobian = config.get("image_jacobian") or {}
    if jacobian.get("calibrated") is True:
        matrix = jacobian.get("pixels_per_radian")
        joint_order = jacobian.get("joint_order")
        if not isinstance(joint_order, list) or not joint_order:
            errors.append("image_jacobian.joint_order must be non-empty")
        elif not _valid_matrix(matrix, 2, len(joint_order)):
            errors.append("image_jacobian.pixels_per_radian must be a 2xN numeric matrix")

    output = config.get("output_policy") or {}
    if output.get("dry_run_only") is not True:
        errors.append("output_policy.dry_run_only must remain true in v1")
    if output.get("publish_ros_joint_commands") is not False:
        errors.append("output_policy.publish_ros_joint_commands must remain false in v1")
    if output.get("open_serial_port") is not False:
        errors.append("output_policy.open_serial_port must remain false in v1")
    return errors


def _valid_matrix(value: Any, rows: int, cols: int) -> bool:
    return (
        isinstance(value, list)
        and len(value) == rows
        and all(
            isinstance(row, list)
            and len(row) == cols
            and all(isinstance(item, (int, float)) for item in row)
            for row in value
        )
    )


def bbox_center_xy(bbox_xywh: Sequence[float]) -> tuple[float, float]:
    if len(bbox_xywh) < 4:
        raise ValueError("bbox_xywh requires four values")
    x, y, width, height = (float(value) for value in bbox_xywh[:4])
    if width <= 0 or height <= 0:
        raise ValueError("bbox width and height must be positive")
    return x + width / 2.0, y + height / 2.0


def robust_center(
    centers: Iterable[Sequence[float]],
) -> dict[str, Any]:
    points = [(float(point[0]), float(point[1])) for point in centers]
    if not points:
        raise ValueError("at least one center sample is required")
    u = statistics.median(point[0] for point in points)
    v = statistics.median(point[1] for point in points)
    distances = [math.hypot(point[0] - u, point[1] - v) for point in points]
    return {
        "center_uv": [round(u, 3), round(v, 3)],
        "sample_count": len(points),
        "max_jitter_px": round(max(distances), 3),
        "median_jitter_px": round(statistics.median(distances), 3),
    }


@dataclass(frozen=True)
class TrackingDecision:
    status: str
    center_uv: tuple[float, float] | None
    error_uv: tuple[float, float] | None
    max_jitter_px: float | None
    stable_frames: int


class StableTargetTracker:
    def __init__(
        self,
        *,
        target_uv: Sequence[float],
        stable_frames_required: int,
        max_center_jitter_px: float,
        deadband_u_px: float,
        deadband_v_px: float,
        lost_frame_limit: int,
    ) -> None:
        if stable_frames_required <= 0:
            raise ValueError("stable_frames_required must be positive")
        self.target_uv = (float(target_uv[0]), float(target_uv[1]))
        self.required = int(stable_frames_required)
        self.max_jitter = float(max_center_jitter_px)
        self.deadband_u = float(deadband_u_px)
        self.deadband_v = float(deadband_v_px)
        self.lost_frame_limit = max(1, int(lost_frame_limit))
        self._centers: deque[tuple[float, float]] = deque(maxlen=self.required)
        self._lost_frames = 0

    def update(self, center_uv: Sequence[float] | None) -> TrackingDecision:
        if center_uv is None:
            self._lost_frames += 1
            if self._lost_frames >= self.lost_frame_limit:
                self._centers.clear()
            return TrackingDecision("LOST", None, None, None, len(self._centers))

        self._lost_frames = 0
        self._centers.append((float(center_uv[0]), float(center_uv[1])))
        summary = robust_center(self._centers)
        center = tuple(summary["center_uv"])
        jitter = float(summary["max_jitter_px"])
        error = (center[0] - self.target_uv[0], center[1] - self.target_uv[1])
        if len(self._centers) < self.required:
            status = "ACQUIRING"
        elif jitter > self.max_jitter:
            status = "UNSTABLE"
        elif abs(error[0]) <= self.deadband_u and abs(error[1]) <= self.deadband_v:
            status = "ALIGNED"
        else:
            status = "TRACKING"
        return TrackingDecision(status, center, error, jitter, len(self._centers))


def damped_least_squares_joint_step(
    error_uv: Sequence[float],
    pixels_per_radian: Sequence[Sequence[float]],
    *,
    gain: float,
    damping: float,
    max_joint_step_rad: float,
) -> list[float]:
    """Return dq for J*dq = -error using a damped 2D pseudoinverse."""
    if len(pixels_per_radian) != 2 or not pixels_per_radian[0]:
        raise ValueError("pixels_per_radian must be a 2xN matrix")
    columns = len(pixels_per_radian[0])
    if len(pixels_per_radian[1]) != columns:
        raise ValueError("pixels_per_radian rows must have equal length")
    j0 = [float(value) for value in pixels_per_radian[0]]
    j1 = [float(value) for value in pixels_per_radian[1]]
    lam2 = float(damping) ** 2
    a = sum(value * value for value in j0) + lam2
    b = sum(x * y for x, y in zip(j0, j1))
    d = sum(value * value for value in j1) + lam2
    determinant = a * d - b * b
    if abs(determinant) < 1e-12:
        raise ValueError("image Jacobian is singular")
    inv00, inv01 = d / determinant, -b / determinant
    inv10, inv11 = -b / determinant, a / determinant
    e0, e1 = float(error_uv[0]), float(error_uv[1])
    y0 = inv00 * e0 + inv01 * e1
    y1 = inv10 * e0 + inv11 * e1
    limit = abs(float(max_joint_step_rad))
    steps = []
    for col in range(columns):
        raw = -float(gain) * (j0[col] * y0 + j1[col] * y1)
        steps.append(max(-limit, min(limit, raw)))
    return steps
