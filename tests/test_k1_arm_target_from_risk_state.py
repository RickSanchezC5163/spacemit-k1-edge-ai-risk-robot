from __future__ import annotations

import json
import unittest
from pathlib import Path

from tools.publish_k1_arm_target_from_risk_state import (
    camera_surface_to_planning_center,
    select_blockage_target,
)


ROOT = Path(__file__).resolve().parents[1]


class K1ArmTargetFromRiskStateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.config = json.loads(
            (ROOT / "configs" / "arm_d435_visual_servo_config.json").read_text(
                encoding="utf-8"
            )
        )

    def test_converts_optical_surface_to_field_calibrated_moveit_center(self) -> None:
        center = camera_surface_to_planning_center(
            {"x": 0.01, "y": 0.02, "z": 0.30}, self.config
        )
        self.assertAlmostEqual(center[0], 0.0163, places=4)
        self.assertAlmostEqual(center[1], 0.3130, places=4)
        self.assertAlmostEqual(center[2], -0.0750, places=4)

    def test_selects_highest_confidence_gate_passed_blockage(self) -> None:
        state = {
            "current_detections": [
                {
                    "class_name": "crack",
                    "confidence": 0.99,
                    "camera_point_xyz_m": {"x": 0.0, "y": 0.0, "z": 0.3},
                },
                {
                    "class_name": "blockage",
                    "confidence": 0.20,
                    "camera_point_xyz_m": {"x": 0.0, "y": 0.0, "z": 0.3},
                    "approach_risk_gate": {"allowed": True},
                },
                {
                    "class_name": "blockage",
                    "confidence": 0.80,
                    "camera_point_xyz_m": {"x": 0.02, "y": 0.0, "z": 0.3},
                    "approach_risk_gate": {"allowed": True},
                },
            ]
        }
        target = select_blockage_target(state, self.config, 0.15)
        self.assertIsNotNone(target)
        assert target is not None
        self.assertEqual(target["confidence"], 0.80)

    def test_rejects_blockage_that_failed_approach_gate(self) -> None:
        state = {
            "current_detections": [
                {
                    "class_name": "blockage",
                    "confidence": 0.90,
                    "camera_point_xyz_m": {"x": 0.0, "y": 0.0, "z": 0.3},
                    "approach_risk_gate": {"allowed": False},
                }
            ]
        }
        self.assertIsNone(select_blockage_target(state, self.config, 0.15))


if __name__ == "__main__":
    unittest.main()
