from __future__ import annotations

import json
import unittest
from pathlib import Path

from src.arm_wrist_visual_servo import (
    StableTargetTracker,
    bbox_center_xy,
    damped_least_squares_joint_step,
    robust_center,
    validate_visual_servo_config,
)


ROOT = Path(__file__).resolve().parents[1]


class ArmWristVisualServoTests(unittest.TestCase):
    def test_repository_config_is_fail_closed_and_valid(self) -> None:
        for name in (
            "arm_wrist_visual_servo_config.json",
            "arm_d435_visual_servo_config.json",
        ):
            config = json.loads((ROOT / "configs" / name).read_text(encoding="utf-8"))
            self.assertEqual(validate_visual_servo_config(config), [], name)
            if config["tcp_target_pixel"]["calibrated"]:
                self.assertGreater(config["tcp_target_pixel"]["sample_count"], 0)
                self.assertIsNotNone(config["tcp_target_pixel"]["calibrated_at"])
            self.assertFalse(config["image_jacobian"]["calibrated"])
            self.assertTrue(config["output_policy"]["dry_run_only"])

    def test_bbox_center_and_robust_center(self) -> None:
        self.assertEqual(bbox_center_xy([10, 20, 30, 40]), (25.0, 40.0))
        summary = robust_center([(99, 201), (100, 200), (101, 199)])
        self.assertEqual(summary["center_uv"], [100.0, 200.0])
        self.assertEqual(summary["sample_count"], 3)

    def test_tracker_requires_stability_then_aligns(self) -> None:
        tracker = StableTargetTracker(
            target_uv=(100, 200),
            stable_frames_required=3,
            max_center_jitter_px=4,
            deadband_u_px=3,
            deadband_v_px=3,
            lost_frame_limit=2,
        )
        self.assertEqual(tracker.update((102, 199)).status, "ACQUIRING")
        self.assertEqual(tracker.update((101, 201)).status, "ACQUIRING")
        decision = tracker.update((99, 200))
        self.assertEqual(decision.status, "ALIGNED")
        self.assertEqual(decision.center_uv, (101.0, 200.0))

    def test_tracker_clears_after_detection_loss(self) -> None:
        tracker = StableTargetTracker(
            target_uv=(100, 200),
            stable_frames_required=2,
            max_center_jitter_px=4,
            deadband_u_px=3,
            deadband_v_px=3,
            lost_frame_limit=2,
        )
        tracker.update((100, 200))
        self.assertEqual(tracker.update(None).stable_frames, 1)
        self.assertEqual(tracker.update(None).stable_frames, 0)

    def test_damped_step_moves_against_pixel_error_and_clamps(self) -> None:
        step = damped_least_squares_joint_step(
            (100.0, -80.0),
            [[100.0, 0.0, 0.0], [0.0, 100.0, 0.0]],
            gain=1.0,
            damping=0.0,
            max_joint_step_rad=0.2,
        )
        self.assertEqual(step, [-0.2, 0.2, -0.0])


if __name__ == "__main__":
    unittest.main()
