#!/usr/bin/env python3
"""Inspect the measured arm mapping without accessing arm hardware."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.arm_joint_calibration import ArmJointCalibration, DEFAULT_CONFIG  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--pulses", type=int, nargs=5, metavar=("P1", "P2", "P3", "P4", "P5"))
    mode.add_argument("--joints-deg", type=float, nargs=3, metavar=("J1", "J2", "J3"))
    mode.add_argument("--pose")
    parser.add_argument(
        "--gripper",
        choices=("closed", "half_open", "fully_open"),
        default="closed",
    )
    args = parser.parse_args()

    calibration = ArmJointCalibration.from_file(args.config)
    if args.pulses is not None:
        pulses = {index + 1: value for index, value in enumerate(args.pulses)}
        payload = {
            "pulses": pulses,
            "joints_deg": calibration.pulses_to_degrees(pulses),
            "joints_rad": calibration.pulses_to_radians(pulses),
        }
    elif args.joints_deg is not None:
        joints = dict(zip(("j1", "j2", "j3"), args.joints_deg))
        payload = {
            "joints_deg": joints,
            "gripper_state": args.gripper,
            "pulses": calibration.degrees_to_pulses(joints, gripper_state=args.gripper),
        }
    else:
        pose = calibration.pose(args.pose)
        pulses = pose["pulses"]
        payload = {
            "name": args.pose,
            "source": pose,
            "computed_joints_deg": calibration.pulses_to_degrees(pulses),
            "computed_joints_rad": calibration.pulses_to_radians(pulses),
        }

    print(json.dumps(payload, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
