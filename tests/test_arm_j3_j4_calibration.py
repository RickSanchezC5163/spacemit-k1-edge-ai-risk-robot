from __future__ import annotations

import math
import unittest

from src.arm_j3_j4_calibration import fit_anchored_linear, fit_j3_candidate, fit_j4_candidate
from src.arm_joint_calibration import ArmJointCalibration


class ArmJ3J4CalibrationTests(unittest.TestCase):
    def test_anchored_fit_recovers_scale(self) -> None:
        fit = fit_anchored_linear(
            [(0.0, 1.0), (1.0, 3.0), (2.0, 5.0), (3.0, 7.0)],
            anchor=(0.0, 1.0),
            minimum_angle_span_rad=1.0,
        )
        self.assertAlmostEqual(fit.slope, 2.0)
        self.assertAlmostEqual(fit.intercept, 1.0)
        self.assertAlmostEqual(fit.rmse_rad, 0.0)

    def test_j4_candidate_uses_home_anchor(self) -> None:
        document = {
            "points": [
                {"joint": "j4", "label": "low", "is_home": False, "urdf_angle_rad": -1.0, "pulses": {"4": 200}},
                {"joint": "j4", "label": "home", "is_home": True, "urdf_angle_rad": 0.0, "pulses": {"4": 300}},
                {"joint": "j4", "label": "high", "is_home": False, "urdf_angle_rad": 1.0, "pulses": {"4": 400}},
            ]
        }
        fit = fit_j4_candidate(document)
        self.assertAlmostEqual(fit["rad_per_pulse"], 0.01)
        self.assertAlmostEqual(fit["intercept"], -3.0)

    def test_j3_candidate_can_expand_current_scale(self) -> None:
        calibration = ArmJointCalibration.from_file()
        home = {1: 498, 2: 717, 3: 564, 4: 248, 5: 484}
        points = []
        for label, p3 in (("home", 564), ("middle", 700), ("far", 850)):
            pulses = {**home, 3: p3}
            geometric = calibration.pulses_to_radians(pulses)["j3"]
            home_geometric = calibration.pulses_to_radians(home)["j3"]
            target = 1.92 - 1.6 * (geometric - home_geometric)
            points.append(
                {
                    "joint": "j3",
                    "label": label,
                    "is_home": label == "home",
                    "urdf_angle_rad": target,
                    "pulses": pulses,
                }
            )
        fit = fit_j3_candidate({"points": points}, calibration)
        self.assertAlmostEqual(fit["slope"], -1.6)
        self.assertEqual(fit["direction"], "negative")

    def test_rejects_narrow_angle_span(self) -> None:
        with self.assertRaisesRegex(ValueError, "angle span"):
            fit_anchored_linear(
                [(0.0, 0.0), (1.0, math.radians(2.0)), (2.0, math.radians(4.0))],
                anchor=(0.0, 0.0),
                minimum_angle_span_rad=math.radians(20.0),
            )


if __name__ == "__main__":
    unittest.main()
