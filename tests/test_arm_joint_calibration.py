from __future__ import annotations

import math
import unittest

from src.arm_joint_calibration import ArmJointCalibration


class ArmJointCalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.calibration = ArmJointCalibration.from_file()

    def assertJointAlmostEqual(self, actual: dict[str, float], expected: dict[str, float], places: int = 5) -> None:
        for joint, value in expected.items():
            self.assertAlmostEqual(actual[joint], value, places=places, msg=joint)

    def test_measured_calibration_anchors(self) -> None:
        self.assertJointAlmostEqual(
            self.calibration.pulses_to_degrees({1: 507, 2: 418, 3: 0}),
            {"j1": 0.0, "j2": 0.0, "j3": 0.0, "j4": 0.0},
        )
        self.assertAlmostEqual(self.calibration.pulses_to_degrees({1: 127, 2: 418, 3: 0})["j1"], -90.0)
        self.assertAlmostEqual(self.calibration.pulses_to_degrees({1: 903, 2: 418, 3: 0})["j1"], 90.0)
        self.assertJointAlmostEqual(
            self.calibration.pulses_to_degrees({1: 507, 2: 441, 3: 916}),
            {"j1": 0.0, "j2": 0.0, "j3": 90.0, "j4": 0.0},
        )
        self.assertJointAlmostEqual(
            self.calibration.pulses_to_degrees({1: 507, 2: 44, 3: 919}),
            {"j1": 0.0, "j2": 90.0, "j3": 90.0, "j4": 0.0},
        )

    def test_startup_home_conversion(self) -> None:
        home = self.calibration.pulses_to_degrees({1: 497, 2: 716, 3: 559})
        self.assertAlmostEqual(home["j1"], -2.3684210526315788)
        self.assertAlmostEqual(home["j2"], -64.36249212995675)
        self.assertAlmostEqual(home["j3"], 55.134374974224755)

    def test_provisional_j3_j4_home_anchors(self) -> None:
        pulses = {1: 498, 2: 717, 3: 564, 4: 248, 5: 484}
        urdf = self.calibration.pulses_to_urdf_radians(pulses)
        self.assertAlmostEqual(urdf["j1"], 0.415948)
        self.assertAlmostEqual(urdf["j3"], 1.92)
        self.assertAlmostEqual(urdf["j4"], -0.636802)
        self.assertEqual(
            self.calibration.urdf_radians_to_pulses(urdf),
            {1: 498, 2: 717, 3: 564, 4: 248, 5: 469},
        )

    def test_live_urdf_round_trip(self) -> None:
        source = {1: 489, 2: 701, 3: 564, 4: 264, 5: 466}
        urdf = self.calibration.pulses_to_urdf_radians(source)
        recovered = self.calibration.urdf_radians_to_pulses(urdf)
        for servo_id in (1, 2, 3, 4):
            self.assertAlmostEqual(recovered[servo_id], source[servo_id], delta=1)

    def test_live_direction_mapping(self) -> None:
        reference = {1: 498, 2: 717, 3: 564, 4: 248, 5: 484}
        baseline = self.calibration.pulses_to_urdf_radians(reference)

        j1_changed = self.calibration.pulses_to_urdf_radians({**reference, 1: 520})
        self.assertLess(j1_changed["j1"], baseline["j1"])

        j2_changed = self.calibration.pulses_to_urdf_radians({**reference, 2: 700})
        self.assertGreater(j2_changed["j2"], baseline["j2"])

        j3_changed = self.calibration.pulses_to_urdf_radians({**reference, 3: 600})
        self.assertLess(j3_changed["j3"], baseline["j3"])

        j4_changed = self.calibration.pulses_to_urdf_radians({**reference, 4: 200})
        self.assertGreater(j4_changed["j4"], baseline["j4"])

    def test_provisional_j3_second_point_is_ninety_degrees_from_home(self) -> None:
        home = self.calibration.pulses_to_urdf_radians(
            {1: 498, 2: 717, 3: 564, 4: 248, 5: 484}
        )
        target = self.calibration.pulses_to_urdf_radians(
            {1: 498, 2: 717, 3: 924, 4: 248, 5: 484}
        )
        self.assertAlmostEqual(math.degrees(target["j3"] - home["j3"]), -90.0)

    def test_validated_target_round_trip(self) -> None:
        pulses = self.calibration.degrees_to_pulses({"j1": 0.0, "j2": 30.0, "j3": 90.0})
        self.assertEqual(pulses, {1: 507, 2: 309, 3: 917, 4: 259, 5: 469})
        joints = self.calibration.pulses_to_degrees(pulses)
        self.assertAlmostEqual(joints["j2"], 30.0, delta=0.1)
        self.assertAlmostEqual(joints["j3"], 90.0, delta=0.1)

    def test_radian_conversion_and_gripper_states(self) -> None:
        pulses = self.calibration.radians_to_pulses(
            {"j1": 0.0, "j2": math.radians(30.0), "j3": math.radians(90.0)},
            gripper_state="fully_open",
        )
        self.assertEqual(pulses[5], 212)
        with self.assertRaises(ValueError):
            self.calibration.degrees_to_pulses(
                {"j1": 0.0, "j2": 0.0, "j3": 0.0},
                gripper_state="invalid",
            )


if __name__ == "__main__":
    unittest.main()
