from __future__ import annotations

import unittest

from tools.check_k1_arm_handoff_result import validate_result


class ArmHandoffResultTests(unittest.TestCase):
    def test_accepts_completed_hardware_result(self) -> None:
        errors = validate_result(
            {
                "status": "succeeded",
                "hardware_executed": True,
                "automatic_home_attempted": False,
                "obstacle_removed": True,
                "returned_home": True,
                "base_zero_maintained": True,
                "post_verification": {"accepted": True},
            }
        )
        self.assertEqual(errors, [])

    def test_rejects_dry_run_or_failed_result(self) -> None:
        errors = validate_result(
            {
                "status": "succeeded_dry_run",
                "hardware_executed": False,
                "automatic_home_attempted": False,
            }
        )
        self.assertTrue(any("not successful" in error for error in errors))
        self.assertTrue(any("hardware execution" in error for error in errors))

    def test_rejects_unreviewed_automatic_home(self) -> None:
        errors = validate_result(
            {
                "status": "succeeded",
                "hardware_executed": True,
                "automatic_home_attempted": True,
            }
        )
        self.assertTrue(any("recovery policy" in error for error in errors))

    def test_rejects_hardware_result_without_full_clearance_evidence(self) -> None:
        errors = validate_result(
            {
                "status": "succeeded",
                "hardware_executed": True,
                "automatic_home_attempted": False,
                "obstacle_removed": False,
                "returned_home": False,
                "base_zero_maintained": False,
                "post_verification": {"accepted": False},
            }
        )
        self.assertTrue(any("obstacle removal" in error for error in errors))
        self.assertTrue(any("Home return" in error for error in errors))
        self.assertTrue(any("continuous base zero" in error for error in errors))
        self.assertTrue(any("post-removal" in error for error in errors))

    def test_accepts_explicit_simulated_result(self) -> None:
        errors = validate_result(
            {
                "status": "succeeded_simulation",
                "simulation": True,
                "hardware_executed": False,
                "automatic_home_attempted": False,
                "duration_s": 30.0,
            },
            mode="simulated",
        )
        self.assertEqual(errors, [])

    def test_simulation_mode_rejects_hardware_or_ambiguous_result(self) -> None:
        errors = validate_result(
            {
                "status": "succeeded_simulation",
                "simulation": False,
                "hardware_executed": True,
                "automatic_home_attempted": False,
                "duration_s": 0,
            },
            mode="simulated",
        )
        self.assertTrue(any("explicitly marked" in error for error in errors))
        self.assertTrue(any("hardware was not executed" in error for error in errors))
        self.assertTrue(any("positive duration" in error for error in errors))


if __name__ == "__main__":
    unittest.main()
