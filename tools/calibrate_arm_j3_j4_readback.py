#!/usr/bin/env python3
"""Capture real feedback points and fit candidate J3/J4 URDF mappings."""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from pathlib import Path
from typing import Any


REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from src.arm_j3_j4_calibration import fit_j3_candidate, fit_j4_candidate
from src.arm_joint_calibration import DEFAULT_CONFIG, ArmJointCalibration


SCHEMA = "arm_j3_j4_live_points_v1"
DEFAULT_POINTS = REPO_ROOT / "outputs" / "arm_j3_j4_calibration_points.json"


def load_document(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {"schema_version": SCHEMA, "created_at_unix": time.time(), "points": []}
    document = json.loads(path.read_text(encoding="utf-8"))
    if document.get("schema_version") != SCHEMA:
        raise ValueError(f"unsupported point schema in {path}")
    return document


def save_document(path: Path, document: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def collect_feedback(
    sample_count: int,
    timeout_s: float,
    *,
    reference_topic: str | None,
    reference_joint: str,
) -> tuple[list[dict[int, int]], float | None]:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from sensor_msgs.msg import JointState

    samples: list[dict[int, int]] = []
    reference_angle_rad: float | None = None
    rclpy.init()

    class Collector(Node):
        def __init__(self) -> None:
            super().__init__("arm_j3_j4_calibration_capture")
            self.subscription = self.create_subscription(
                String, "/arm_bus/raw_feedback", self.on_feedback, 20
            )
            self.reference_subscription = None
            if reference_topic:
                self.reference_subscription = self.create_subscription(
                    JointState, reference_topic, self.on_reference, 20
                )

        def on_feedback(self, message: String) -> None:
            try:
                payload = json.loads(message.data)
                pulses = {int(key): int(value) for key, value in payload["positions"].items()}
            except (KeyError, TypeError, ValueError, json.JSONDecodeError):
                return
            if all(servo_id in pulses for servo_id in (1, 2, 3, 4, 5)):
                samples.append(pulses)

        def on_reference(self, message: JointState) -> None:
            nonlocal reference_angle_rad
            try:
                index = message.name.index(reference_joint)
                reference_angle_rad = float(message.position[index])
            except (ValueError, IndexError):
                return

    node = Collector()
    deadline = time.monotonic() + timeout_s
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            reference_ready = reference_topic is None or reference_angle_rad is not None
            if len(samples) >= sample_count and reference_ready:
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if len(samples) < sample_count:
        raise TimeoutError(f"received {len(samples)}/{sample_count} valid feedback samples")
    if reference_topic and reference_angle_rad is None:
        raise TimeoutError(f"no {reference_joint} reference received from {reference_topic}")
    return samples, reference_angle_rad


def summarize_samples(samples: list[dict[int, int]]) -> tuple[dict[str, float], dict[str, int]]:
    medians: dict[str, float] = {}
    spreads: dict[str, int] = {}
    for servo_id in (1, 2, 3, 4, 5):
        values = [sample[servo_id] for sample in samples]
        medians[str(servo_id)] = float(statistics.median(values))
        spreads[str(servo_id)] = max(values) - min(values)
    return medians, spreads


def capture(args: argparse.Namespace) -> int:
    samples, reference_angle_rad = collect_feedback(
        args.samples,
        args.timeout,
        reference_topic=args.angle_from_topic,
        reference_joint=args.joint,
    )
    pulses, spreads = summarize_samples(samples)
    relevant_ids = (2, 3) if args.joint == "j3" else (4,)
    unstable = [servo_id for servo_id in relevant_ids if spreads[str(servo_id)] > args.max_spread]
    if unstable and not args.accept_unstable:
        raise RuntimeError(
            f"capture rejected: pulse spread exceeds {args.max_spread} on IDs {unstable}; "
            "hold the joint still and retry"
        )

    document = load_document(args.output)
    if any(point["label"] == args.label for point in document["points"]):
        raise ValueError(f"duplicate point label: {args.label}")
    angle_deg = (
        math.degrees(reference_angle_rad)
        if reference_angle_rad is not None
        else float(args.angle_deg)
    )
    point = {
        "label": args.label,
        "joint": args.joint,
        "is_home": args.home,
        "urdf_angle_deg": angle_deg,
        "urdf_angle_rad": math.radians(angle_deg),
        "angle_source": args.angle_from_topic or "command_line",
        "pulses": pulses,
        "pulse_spread": spreads,
        "sample_count": len(samples),
        "captured_at_unix": time.time(),
    }
    document["points"].append(point)
    save_document(args.output, document)
    print(json.dumps(point, ensure_ascii=False, indent=2))
    return 0


def fit(args: argparse.Namespace) -> int:
    document = load_document(args.input)
    calibration = ArmJointCalibration.from_file(args.calibration)
    candidates: dict[str, Any] = {
        "schema_version": "arm_j3_j4_candidate_fit_v1",
        "source_points": str(args.input),
        "generated_at_unix": time.time(),
        "approved": False,
    }
    if args.joint in ("j3", "both"):
        candidates["j3"] = fit_j3_candidate(document, calibration)
    if args.joint in ("j4", "both"):
        candidates["j4"] = fit_j4_candidate(document)
    save_document(args.output, candidates)
    print(json.dumps(candidates, ensure_ascii=False, indent=2))
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    capture_parser = subparsers.add_parser("capture", help="Capture one stationary pose from ROS feedback.")
    capture_parser.add_argument("--joint", choices=("j3", "j4"), required=True)
    capture_parser.add_argument("--label", required=True)
    angle_group = capture_parser.add_mutually_exclusive_group(required=True)
    angle_group.add_argument("--angle-deg", type=float)
    angle_group.add_argument(
        "--angle-from-topic",
        metavar="TOPIC",
        help="Read the selected joint angle from a JointState topic, normally /joint_states.",
    )
    capture_parser.add_argument("--home", action="store_true")
    capture_parser.add_argument("--samples", type=int, default=20)
    capture_parser.add_argument("--timeout", type=float, default=8.0)
    capture_parser.add_argument("--max-spread", type=int, default=6)
    capture_parser.add_argument("--accept-unstable", action="store_true")
    capture_parser.add_argument("--output", type=Path, default=DEFAULT_POINTS)
    capture_parser.set_defaults(handler=capture)

    fit_parser = subparsers.add_parser("fit", help="Fit a candidate without changing active calibration.")
    fit_parser.add_argument("--joint", choices=("j3", "j4", "both"), default="both")
    fit_parser.add_argument("--input", type=Path, default=DEFAULT_POINTS)
    fit_parser.add_argument(
        "--output",
        type=Path,
        default=REPO_ROOT / "outputs" / "arm_j3_j4_candidate_fit.json",
    )
    fit_parser.add_argument("--calibration", type=Path, default=DEFAULT_CONFIG)
    fit_parser.set_defaults(handler=fit)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if getattr(args, "samples", 1) < 5:
        raise ValueError("at least five feedback samples are required")
    return args.handler(args)


if __name__ == "__main__":
    raise SystemExit(main())
