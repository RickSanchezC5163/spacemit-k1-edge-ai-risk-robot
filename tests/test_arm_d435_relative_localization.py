from __future__ import annotations

import unittest

from src.arm_d435_relative_localization import (
    arm_point_to_ground_height,
    optical_point_to_arm_base_bottom,
    robust_point_summary,
    validate_arm_relative_geometry,
)


GEOMETRY = {
    "d435_optical_center_height_ground_m": 0.115,
    "arm_base_bottom_height_ground_m": 0.1,
    "arm_base_bottom_behind_d435_m": 0.1,
    "d435_lateral_offset_from_arm_base_m": 0.0,
    "assume_camera_level": True,
}


class ArmD435RelativeLocalizationTests(unittest.TestCase):
    def test_geometry_is_valid(self) -> None:
        self.assertEqual(validate_arm_relative_geometry(GEOMETRY), [])

    def test_optical_axes_map_into_arm_frame(self) -> None:
        point = optical_point_to_arm_base_bottom((0.1, 0.05, 0.5), GEOMETRY)
        self.assertAlmostEqual(point[0], 0.6)
        self.assertAlmostEqual(point[1], -0.1)
        self.assertAlmostEqual(point[2], -0.035)
        self.assertAlmostEqual(arm_point_to_ground_height(point, GEOMETRY), 0.065)

    def test_robust_point_summary(self) -> None:
        summary = robust_point_summary(
            [(0.6, 0.0, -0.05), (0.601, 0.001, -0.051), (0.599, -0.001, -0.049)]
        )
        self.assertEqual(summary["center_xyz_m"], [0.6, 0.0, -0.05])
        self.assertEqual(summary["sample_count"], 3)


if __name__ == "__main__":
    unittest.main()
