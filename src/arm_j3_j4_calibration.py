"""Fitting helpers for live J3/J4 pulse-to-URDF calibration."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Iterable, Mapping

from src.arm_joint_calibration import ArmJointCalibration


@dataclass(frozen=True)
class AnchoredLinearFit:
    slope: float
    intercept: float
    rmse_rad: float
    max_error_rad: float
    input_span: float
    angle_span_rad: float
    point_count: int

    def predict(self, value: float) -> float:
        return self.intercept + self.slope * value

    def as_dict(self) -> dict[str, float | int]:
        return {
            "slope": self.slope,
            "intercept": self.intercept,
            "rmse_rad": self.rmse_rad,
            "rmse_deg": math.degrees(self.rmse_rad),
            "max_error_rad": self.max_error_rad,
            "max_error_deg": math.degrees(self.max_error_rad),
            "input_span": self.input_span,
            "angle_span_rad": self.angle_span_rad,
            "angle_span_deg": math.degrees(self.angle_span_rad),
            "point_count": self.point_count,
        }


def fit_anchored_linear(
    samples: Iterable[tuple[float, float]],
    *,
    anchor: tuple[float, float],
    minimum_angle_span_rad: float,
) -> AnchoredLinearFit:
    points = list(samples)
    if len(points) < 3:
        raise ValueError("at least three calibration points are required")
    x0, y0 = anchor
    denominator = sum((x - x0) ** 2 for x, _ in points)
    if denominator <= 1e-12:
        raise ValueError("calibration input values have no usable span")
    slope = sum((x - x0) * (y - y0) for x, y in points) / denominator
    intercept = y0 - slope * x0
    errors = [(intercept + slope * x) - y for x, y in points]
    angle_span = max(y for _, y in points) - min(y for _, y in points)
    if angle_span < minimum_angle_span_rad:
        raise ValueError(
            f"angle span {math.degrees(angle_span):.1f}deg is below required "
            f"{math.degrees(minimum_angle_span_rad):.1f}deg"
        )
    return AnchoredLinearFit(
        slope=slope,
        intercept=intercept,
        rmse_rad=math.sqrt(sum(error * error for error in errors) / len(errors)),
        max_error_rad=max(abs(error) for error in errors),
        input_span=max(x for x, _ in points) - min(x for x, _ in points),
        angle_span_rad=angle_span,
        point_count=len(points),
    )


def _joint_points(document: Mapping[str, Any], joint: str) -> list[Mapping[str, Any]]:
    points = [point for point in document.get("points", []) if point.get("joint") == joint]
    if len(points) < 3:
        raise ValueError(f"{joint} requires at least three captured points")
    return points


def _home_point(points: list[Mapping[str, Any]], joint: str) -> Mapping[str, Any]:
    homes = [point for point in points if point.get("is_home")]
    if len(homes) != 1:
        raise ValueError(f"{joint} requires exactly one point marked is_home")
    return homes[0]


def fit_j3_candidate(
    document: Mapping[str, Any],
    calibration: ArmJointCalibration,
    *,
    minimum_angle_span_deg: float = 20.0,
) -> dict[str, Any]:
    points = _joint_points(document, "j3")
    home = _home_point(points, "j3")

    def geometric(point: Mapping[str, Any]) -> float:
        return calibration.pulses_to_radians(point["pulses"])["j3"]

    fit = fit_anchored_linear(
        [(geometric(point), float(point["urdf_angle_rad"])) for point in points],
        anchor=(geometric(home), float(home["urdf_angle_rad"])),
        minimum_angle_span_rad=math.radians(minimum_angle_span_deg),
    )
    result = fit.as_dict()
    result.update(
        {
            "joint": "j3",
            "model": "urdf_rad = intercept + slope * coupled_geometric_j3_rad",
            "direction": "negative" if fit.slope < 0.0 else "positive",
            "home_label": home["label"],
        }
    )
    return result


def fit_j4_candidate(
    document: Mapping[str, Any],
    *,
    minimum_angle_span_deg: float = 30.0,
) -> dict[str, Any]:
    points = _joint_points(document, "j4")
    home = _home_point(points, "j4")

    def pulse(point: Mapping[str, Any]) -> float:
        pulses = point["pulses"]
        return float(pulses.get("4", pulses.get(4)))

    fit = fit_anchored_linear(
        [(pulse(point), float(point["urdf_angle_rad"])) for point in points],
        anchor=(pulse(home), float(home["urdf_angle_rad"])),
        minimum_angle_span_rad=math.radians(minimum_angle_span_deg),
    )
    result = fit.as_dict()
    result.update(
        {
            "joint": "j4",
            "model": "urdf_rad = intercept + slope * servo_4_pulse",
            "rad_per_pulse": fit.slope,
            "pulse_per_degree": 1.0 / math.degrees(fit.slope),
            "direction": "negative" if fit.slope < 0.0 else "positive",
            "home_label": home["label"],
        }
    )
    return result
