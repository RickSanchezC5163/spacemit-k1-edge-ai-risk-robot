from __future__ import annotations

import unittest
from unittest.mock import patch

from src.arm_guarded_serial_trajectory import (
    audit_pulse_trajectory,
    build_multi_servo_move_packet,
    feedback_errors,
    project_joint_trajectory_to_pulse_limits,
)
from src.arm_joint_calibration import ArmJointCalibration
from tools.run_guarded_arm_trajectory_serial import (
    apply_command_rate_gate,
    gripper_pre_open_targets,
    read_positions_with_retries,
)


class ArmGuardedSerialTrajectoryTests(unittest.TestCase):
    def test_official_multi_servo_move_frame(self) -> None:
        frame = build_multi_servo_move_packet(
            {1: 489, 2: 626, 3: 609, 4: 254, 5: 469},
            1500,
        )
        self.assertEqual(
            frame.hex(),
            "5555140305dc0501e90102720203610204fe0005d501",
        )

    def test_first_segment_is_accepted_but_invalid_tail_is_reported(self) -> None:
        candidates = [
            {1: 489, 2: 701, 3: 564, 4: 264, 5: 469},
            {1: 483, 2: 626, 3: 609, 4: 254, 5: 469},
            {1: 518, 2: 81, 3: 1001, 4: 261, 5: 469},
        ]
        audit = audit_pulse_trajectory(
            candidates,
            {1: 489, 2: 701, 3: 564, 4: 264, 5: 466},
            expected_waypoints=3,
            max_segments=1,
        )
        self.assertTrue(audit["ready_for_operator_confirmation"])
        self.assertTrue(audit["selected_prefix_within_calibrated_envelope"])
        self.assertFalse(audit["full_path_within_calibrated_envelope"])

    def test_projects_first_invalid_segment_to_j3_physical_limit(self) -> None:
        status = {
            "state": "PLANNED",
            "success": True,
            "execution_candidate_joint_positions_rad": [
                [0.56759, 0.95782, 0.04827, -0.68084],
                [0.57805, 1.17568, -0.11616, -0.68009],
            ],
        }
        result = project_joint_trajectory_to_pulse_limits(
            status,
            ArmJointCalibration.from_file(),
        )
        self.assertTrue(result["projected_to_hardware_boundary"])
        self.assertFalse(result["exact_target_reached"])
        self.assertEqual(result["pulse_trajectory"][-1][3], 1000)
        self.assertGreater(result["projection_fraction_on_final_segment"], 0.0)
        self.assertLess(result["projection_fraction_on_final_segment"], 1.0)

    def test_keeps_fully_valid_trajectory_unchanged(self) -> None:
        status = {
            "state": "PLANNED",
            "success": True,
            "execution_candidate_joint_positions_rad": [
                [0.44902, -1.51126, 1.91177, -0.68928],
                [0.45948, -1.2934, 1.74734, -0.68853],
            ],
        }
        result = project_joint_trajectory_to_pulse_limits(
            status,
            ArmJointCalibration.from_file(),
        )
        self.assertTrue(result["exact_target_reached"])
        self.assertFalse(result["projected_to_hardware_boundary"])
        self.assertEqual(result["selected_candidate_points"], 2)

    def test_start_mismatch_is_rejected(self) -> None:
        candidates = [
            {1: 489, 2: 701, 3: 564, 4: 264, 5: 469},
            {1: 483, 2: 626, 3: 609, 4: 254, 5: 469},
        ]
        audit = audit_pulse_trajectory(
            candidates,
            {1: 600, 2: 701, 3: 564, 4: 264, 5: 469},
            expected_waypoints=2,
            max_segments=1,
        )
        self.assertFalse(audit["ready_for_operator_confirmation"])
        self.assertIn("current pose differs", audit["errors"][0])

    def test_resume_from_middle_candidate(self) -> None:
        candidates = [
            {1: 489, 2: 701, 3: 564, 4: 264, 5: 212},
            {1: 483, 2: 626, 3: 609, 4: 254, 5: 212},
            {1: 489, 2: 532, 3: 666, 4: 255, 5: 212},
        ]
        audit = audit_pulse_trajectory(
            candidates,
            {1: 483, 2: 629, 3: 605, 4: 258, 5: 216},
            expected_waypoints=3,
            start_index=1,
            max_segments=1,
        )
        self.assertTrue(audit["ready_for_operator_confirmation"])
        self.assertEqual(audit["start_index"], 1)
        self.assertEqual(audit["selected_step_deltas_pulse"], [94])

    def test_feedback_error_is_per_servo(self) -> None:
        self.assertEqual(
            feedback_errors(
                {1: 490, 2: 620, 3: 610, 4: 255, 5: 469},
                {1: 489, 2: 626, 3: 609, 4: 254, 5: 469},
            ),
            {1: 1, 2: 6, 3: 1, 4: 1, 5: 0},
        )

    def test_gripper_opens_through_half_then_full(self) -> None:
        current = {1: 489, 2: 701, 3: 564, 4: 264, 5: 466}
        targets = gripper_pre_open_targets(
            current,
            half_open_pulse=338,
            fully_open_pulse=212,
            tolerance_pulse=20,
        )
        self.assertEqual([name for name, _ in targets], ["half_open", "fully_open"])
        self.assertEqual([target[5] for _, target in targets], [338, 212])

        already_open = {**current, 5: 215}
        self.assertEqual(
            gripper_pre_open_targets(
                already_open,
                half_open_pulse=338,
                fully_open_pulse=212,
                tolerance_pulse=20,
            ),
            [],
        )

    def test_feedback_read_retries_one_short_response(self) -> None:
        expected = object()
        with patch(
            "tools.run_guarded_arm_trajectory_serial.read_positions",
            side_effect=[ValueError("missing servo 5"), expected],
        ) as mocked:
            self.assertIs(
                read_positions_with_retries(object(), timeout_s=0.3, attempts=3),
                expected,
            )
        self.assertEqual(mocked.call_count, 2)

    def test_command_rate_gate(self) -> None:
        audit = {
            "selected_step_deltas_pulse": [55, 65, 56],
            "errors": [],
            "ready_for_operator_confirmation": True,
        }
        apply_command_rate_gate(
            audit,
            duration_ms=900,
            max_rate_pulse_per_s=80.0,
        )
        self.assertTrue(audit["command_rate_within_limit"])
        self.assertAlmostEqual(audit["command_rate_pulse_per_s"], 72.222, places=3)


if __name__ == "__main__":
    unittest.main()
