#!/usr/bin/env python3
"""Calibrate the gripper TCP target pixel at a fixed observation pose.

This tool only reads the wrist camera and optionally updates a JSON config.  It
does not publish ROS commands or open an arm serial port.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.arm_wrist_visual_servo import bbox_center_xy, robust_center, validate_visual_servo_config
from tools.arm_wrist_vision_common import make_detector, open_camera, select_target_detection


DEFAULT_CONFIG = ROOT / "configs" / "arm_wrist_visual_servo_config.json"


def atomic_write_json(path: Path, data: dict) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--samples", type=int, default=20)
    parser.add_argument("--max-jitter-px", type=float, default=15.0)
    parser.add_argument("--write-config", action="store_true")
    parser.add_argument(
        "--auto",
        action="store_true",
        help="start collecting immediately and save as soon as enough stable samples exist",
    )
    parser.add_argument("--output", type=Path, default=ROOT / "outputs" / "arm_wrist_tcp_pixel_calibration.json")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    import cv2

    config = json.loads(args.config.read_text(encoding="utf-8"))
    window_title = str(config.get("display_name") or "Arm wrist TCP pixel calibration")
    errors = validate_visual_servo_config(config)
    errors = [error for error in errors if not error.startswith("tcp_target_pixel.")]
    if errors:
        raise SystemExit("invalid config:\n- " + "\n- ".join(errors))
    detector = make_detector(config["detector"], ROOT)
    capture = open_camera(config["camera"])
    centers: list[tuple[float, float]] = []
    collecting = bool(args.auto)
    result: dict | None = None
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                raise RuntimeError("wrist camera frame read failed")
            detections = detector.detect(frame)
            selected, reason = select_target_detection(detections, config["detector"])
            center = None if selected is None else bbox_center_xy(selected["bbox_xywh"])
            if collecting and center is not None:
                centers.append(center)
                if len(centers) >= args.samples:
                    result = robust_center(centers)
                    collecting = False

            view = frame.copy()
            if center is not None:
                cv2.drawMarker(view, (round(center[0]), round(center[1])), (0, 255, 255), cv2.MARKER_CROSS, 28, 2)
            text = "SPACE start | r reset | q quit"
            if collecting:
                text = f"collecting {len(centers)}/{args.samples}"
            elif result is not None:
                text = f"u={result['center_uv'][0]:.1f} v={result['center_uv'][1]:.1f} jitter={result['max_jitter_px']:.1f}px | ENTER save"
            elif center is None:
                text = f"waiting: {reason} | " + text
            cv2.putText(view, text, (15, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.imshow(window_title, view)
            if args.auto and result is not None:
                break
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                return 1
            if key == ord("r"):
                centers.clear()
                result = None
                collecting = False
            if key == ord(" "):
                centers.clear()
                result = None
                collecting = True
            if key in (10, 13) and result is not None:
                break
    finally:
        capture.release()
        cv2.destroyAllWindows()

    assert result is not None
    if float(result["max_jitter_px"]) > args.max_jitter_px:
        raise SystemExit(
            f"calibration rejected: jitter {result['max_jitter_px']}px > {args.max_jitter_px}px"
        )
    artifact = {
        "schema_version": "arm_wrist_tcp_pixel_calibration_v1",
        "calibrated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "camera": config["camera"],
        "observation_pose": config["observation_pose"],
        "detector": config["detector"],
        **result,
        "hardware_commands_sent": False,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    atomic_write_json(args.output, artifact)
    if args.write_config:
        target = config["tcp_target_pixel"]
        target.update(
            {
                "calibrated": True,
                "u": result["center_uv"][0],
                "v": result["center_uv"][1],
                "image_width": config["camera"]["width"],
                "image_height": config["camera"]["height"],
                "sample_count": result["sample_count"],
                "max_jitter_px": result["max_jitter_px"],
                "calibrated_at": artifact["calibrated_at"],
            }
        )
        atomic_write_json(args.config, config)
    print(json.dumps(artifact, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
