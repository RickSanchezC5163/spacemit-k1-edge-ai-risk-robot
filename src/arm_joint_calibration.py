"""Measured pulse/joint conversion for the installed mechanical arm.

The shoulder and elbow actuators use a coupled linkage, so their conversion is
represented by a 2x2 matrix instead of independent pulse scales. This module is
calculation-only and never opens a serial port.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Mapping


DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "configs" / "arm_joint_calibration_v1.json"


class ArmJointCalibration:
    def __init__(self, data: Mapping[str, Any]) -> None:
        self.data = dict(data)
        if self.data.get("schema_version") != "arm_joint_calibration_v1":
            raise ValueError("unsupported arm calibration schema")

    @classmethod
    def from_file(cls, path: Path | str = DEFAULT_CONFIG) -> "ArmJointCalibration":
        return cls(json.loads(Path(path).read_text(encoding="utf-8")))

    @staticmethod
    def _pulse(pulses: Mapping[int | str, int | float], servo_id: int) -> float:
        if servo_id in pulses:
            return float(pulses[servo_id])
        key = str(servo_id)
        if key in pulses:
            return float(pulses[key])
        raise KeyError(f"missing servo pulse {servo_id}")

    def pulses_to_degrees(self, pulses: Mapping[int | str, int | float]) -> dict[str, float]:
        p1 = self._pulse(pulses, 1)
        p2 = self._pulse(pulses, 2)
        p3 = self._pulse(pulses, 3)

        yaw = self.data["j1_piecewise"]
        p1_zero = float(yaw["zero_pulse"])
        if p1 < p1_zero:
            q1 = (p1 - p1_zero) / float(yaw["negative_pulse_per_degree"])
        else:
            q1 = (p1 - p1_zero) / float(yaw["positive_pulse_per_degree"])

        coupled = self.data["j2_j3_coupled"]
        p2_delta = p2 - float(coupled["pulse_zero"]["2"])
        p3_delta = p3 - float(coupled["pulse_zero"]["3"])
        matrix = coupled["degrees_from_pulse_delta"]
        q2 = float(matrix[0][0]) * p2_delta + float(matrix[0][1]) * p3_delta
        q3 = float(matrix[1][0]) * p2_delta + float(matrix[1][1]) * p3_delta

        return {
            "j1": q1,
            "j2": q2,
            "j3": q3,
            "j4": float(self.data["j4_lock"]["joint_angle_deg"]),
        }

    def pulses_to_radians(self, pulses: Mapping[int | str, int | float]) -> dict[str, float]:
        return {name: math.radians(value) for name, value in self.pulses_to_degrees(pulses).items()}

    def pulses_to_urdf_radians(
        self, pulses: Mapping[int | str, int | float]
    ) -> dict[str, float]:
        """Map measured actuator pulses into the visually aligned URDF frame."""
        mapping = self.data.get("urdf_mapping")
        if not mapping:
            raise ValueError("calibration does not define urdf_mapping")

        current = self.pulses_to_radians(pulses)
        reference = self.pulses_to_radians(mapping["reference_pulses"])
        urdf_reference = mapping["reference_urdf_rad"]
        signs = mapping["geometric_delta_sign"]
        result = {
            joint: float(urdf_reference[joint])
            + float(signs[joint]) * (current[joint] - reference[joint])
            for joint in ("j1", "j2", "j3")
        }

        j3_mapping = mapping.get("j3_live_mapping")
        if j3_mapping:
            j3_reference_pulses = j3_mapping["reference_pulses"]
            coupled = self.data["j2_j3_coupled"]
            reference_p2_delta = self._pulse(j3_reference_pulses, 2) - float(
                coupled["pulse_zero"]["2"]
            )
            reference_p3_delta = self._pulse(j3_reference_pulses, 3) - float(
                coupled["pulse_zero"]["3"]
            )
            matrix = coupled["degrees_from_pulse_delta"]
            j3_reference = math.radians(
                float(matrix[1][0]) * reference_p2_delta
                + float(matrix[1][1]) * reference_p3_delta
            )
            result["j3"] = float(j3_mapping["reference_urdf_rad"]) + float(
                j3_mapping["coupled_geometric_delta_scale"]
            ) * (current["j3"] - j3_reference)

        j4_mapping = mapping.get("j4_live_mapping")
        if j4_mapping:
            p4 = self._pulse(pulses, 4)
            result["j4"] = float(j4_mapping["reference_urdf_rad"]) + float(
                j4_mapping["rad_per_pulse"]
            ) * (p4 - float(j4_mapping["reference_pulse"]))
        elif mapping.get("j4_mode") == "fixed_until_second_angle_anchor":
            result["j4"] = float(urdf_reference["j4"])
        else:
            raise ValueError("calibration does not define a supported j4 URDF mapping")
        return result

    def degrees_to_pulses(
        self,
        joints_deg: Mapping[str, int | float],
        *,
        gripper_state: str = "closed",
    ) -> dict[int, int]:
        q1 = float(joints_deg["j1"])
        q2 = float(joints_deg["j2"])
        q3 = float(joints_deg["j3"])

        yaw = self.data["j1_piecewise"]
        p1_zero = float(yaw["zero_pulse"])
        scale_key = "negative_pulse_per_degree" if q1 < 0.0 else "positive_pulse_per_degree"
        p1 = p1_zero + q1 * float(yaw[scale_key])

        coupled = self.data["j2_j3_coupled"]
        inverse = coupled["pulse_delta_from_degrees"]
        p2 = (
            float(coupled["pulse_zero"]["2"])
            + float(inverse[0][0]) * q2
            + float(inverse[0][1]) * q3
        )
        p3 = (
            float(coupled["pulse_zero"]["3"])
            + float(inverse[1][0]) * q2
            + float(inverse[1][1]) * q3
        )

        states = self.data["gripper"]["states"]
        if gripper_state not in states:
            raise ValueError(f"unknown gripper state: {gripper_state}")

        result = {
            1: round(p1),
            2: round(p2),
            3: round(p3),
            4: int(self.data["j4_lock"]["pulse"]),
            5: int(states[gripper_state]),
        }
        for servo_id, pulse in result.items():
            if not 0 <= pulse <= 1000:
                raise ValueError(f"servo {servo_id} pulse {pulse} outside [0, 1000]")
        return result

    def radians_to_pulses(
        self,
        joints_rad: Mapping[str, int | float],
        *,
        gripper_state: str = "closed",
    ) -> dict[int, int]:
        joints_deg = {
            name: math.degrees(float(joints_rad[name]))
            for name in ("j1", "j2", "j3")
        }
        return self.degrees_to_pulses(joints_deg, gripper_state=gripper_state)

    def urdf_radians_to_pulses(
        self,
        joints_rad: Mapping[str, int | float],
        *,
        gripper_state: str = "closed",
    ) -> dict[int, int]:
        """Invert the live URDF mapping into controller pulse targets."""
        mapping = self.data.get("urdf_mapping")
        if not mapping:
            raise ValueError("calibration does not define urdf_mapping")

        reference_pulses = mapping["reference_pulses"]
        reference_geometric = self.pulses_to_radians(reference_pulses)
        urdf_reference = mapping["reference_urdf_rad"]
        signs = mapping["geometric_delta_sign"]

        geometric = {}
        for joint in ("j1", "j2"):
            sign = float(signs[joint])
            if abs(sign) < 1e-12:
                raise ValueError(f"URDF mapping sign for {joint} cannot be zero")
            geometric[joint] = reference_geometric[joint] + (
                float(joints_rad[joint]) - float(urdf_reference[joint])
            ) / sign

        j3_mapping = mapping.get("j3_live_mapping")
        if not j3_mapping:
            raise ValueError("calibration does not define j3_live_mapping")
        j3_scale = float(j3_mapping["coupled_geometric_delta_scale"])
        if abs(j3_scale) < 1e-12:
            raise ValueError("j3 live mapping scale cannot be zero")
        j3_reference_geometric = self.pulses_to_radians(
            {
                1: reference_pulses["1"],
                2: j3_mapping["reference_pulses"]["2"],
                3: j3_mapping["reference_pulses"]["3"],
            }
        )["j3"]
        geometric["j3"] = j3_reference_geometric + (
            float(joints_rad["j3"]) - float(j3_mapping["reference_urdf_rad"])
        ) / j3_scale

        pulses = self.radians_to_pulses(
            geometric,
            gripper_state=gripper_state,
        )

        j4_mapping = mapping.get("j4_live_mapping")
        if not j4_mapping:
            raise ValueError("calibration does not define j4_live_mapping")
        j4_scale = float(j4_mapping["rad_per_pulse"])
        if abs(j4_scale) < 1e-12:
            raise ValueError("j4 live mapping scale cannot be zero")
        pulses[4] = round(
            float(j4_mapping["reference_pulse"])
            + (
                float(joints_rad["j4"])
                - float(j4_mapping["reference_urdf_rad"])
            )
            / j4_scale
        )
        for servo_id, pulse in pulses.items():
            if not 0 <= pulse <= 1000:
                raise ValueError(f"servo {servo_id} pulse {pulse} outside [0, 1000]")
        return pulses

    def pose(self, name: str) -> dict[str, Any]:
        if name == self.data["zero_pose"]["name"]:
            return dict(self.data["zero_pose"])
        poses = self.data["poses"]
        if name not in poses:
            raise KeyError(f"unknown calibrated pose: {name}")
        return dict(poses[name])
