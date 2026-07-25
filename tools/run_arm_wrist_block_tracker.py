#!/usr/bin/env python3
"""Display wrist-camera blockage tracking relative to the calibrated TCP pixel.

The v1 tool is observation-only.  It never publishes a joint command and never
opens a serial port.  A calibrated image Jacobian only enables logged joint-step
proposals for later review.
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

from src.arm_wrist_visual_servo import (
    StableTargetTracker,
    bbox_center_xy,
    damped_least_squares_joint_step,
    validate_visual_servo_config,
)
from tools.arm_wrist_vision_common import make_detector, open_camera, select_target_detection


DEFAULT_CONFIG = ROOT / "configs" / "arm_wrist_visual_servo_config.json"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "outputs" / "arm_wrist_block_tracker")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    import cv2

    config = json.loads(args.config.read_text(encoding="utf-8"))
    window_title = str(config.get("display_name") or "Arm wrist blockage tracker")
    errors = validate_visual_servo_config(config)
    if errors:
        raise SystemExit("invalid config:\n- " + "\n- ".join(errors))
    target = config["tcp_target_pixel"]
    if target.get("calibrated") is not True:
        raise SystemExit("tcp target pixel is not calibrated; run calibrate_arm_wrist_tcp_pixel.py first")
    tracker_cfg = config["tracking"]
    tracker = StableTargetTracker(
        target_uv=(target["u"], target["v"]),
        stable_frames_required=int(tracker_cfg["stable_frames_required"]),
        max_center_jitter_px=float(tracker_cfg["max_center_jitter_px"]),
        deadband_u_px=float(tracker_cfg["deadband_u_px"]),
        deadband_v_px=float(tracker_cfg["deadband_v_px"]),
        lost_frame_limit=int(tracker_cfg["lost_frame_limit"]),
    )
    detector = make_detector(config["detector"], ROOT)
    capture = open_camera(config["camera"])
    args.output_dir.mkdir(parents=True, exist_ok=True)
    log_path = args.output_dir / "tracking.jsonl"
    target_uv = (round(float(target["u"])), round(float(target["v"])))
    try:
        with log_path.open("a", encoding="utf-8") as log:
            while True:
                ok, frame = capture.read()
                if not ok:
                    raise RuntimeError("wrist camera frame read failed")
                detections = detector.detect(frame)
                selected, reason = select_target_detection(detections, config["detector"])
                raw_center = None if selected is None else bbox_center_xy(selected["bbox_xywh"])
                decision = tracker.update(raw_center)
                joint_step = None
                jacobian = config["image_jacobian"]
                if decision.status == "TRACKING" and jacobian.get("calibrated") is True:
                    joint_step = damped_least_squares_joint_step(
                        decision.error_uv or (0.0, 0.0),
                        jacobian["pixels_per_radian"],
                        gain=float(jacobian["gain"]),
                        damping=float(jacobian["damping"]),
                        max_joint_step_rad=float(jacobian["max_joint_step_rad"]),
                    )

                view = frame.copy()
                cv2.drawMarker(view, target_uv, (0, 255, 0), cv2.MARKER_CROSS, 34, 2)
                if decision.center_uv is not None:
                    center = (round(decision.center_uv[0]), round(decision.center_uv[1]))
                    cv2.drawMarker(view, center, (0, 255, 255), cv2.MARKER_TILTED_CROSS, 28, 2)
                    cv2.line(view, center, target_uv, (255, 255, 0), 2)
                error_text = "error=?"
                if decision.error_uv is not None:
                    error_text = f"du={decision.error_uv[0]:+.1f}px dv={decision.error_uv[1]:+.1f}px"
                cv2.putText(view, f"{decision.status} | {error_text}", (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 255, 255), 2, cv2.LINE_AA)
                policy = "DRY RUN: no arm command"
                if joint_step is not None:
                    names = jacobian["joint_order"]
                    policy += " | proposal " + " ".join(f"{name}={step:+.4f}" for name, step in zip(names, joint_step))
                elif jacobian.get("calibrated") is not True:
                    policy += " | image Jacobian not calibrated"
                cv2.putText(view, policy, (15, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 180, 255), 1, cv2.LINE_AA)
                cv2.putText(view, "green=TCP target, yellow=block center | s save, q quit", (15, 84), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1, cv2.LINE_AA)
                cv2.imshow(window_title, view)

                record = {
                    "at": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                    "status": decision.status,
                    "detector_reason": reason,
                    "center_uv": decision.center_uv,
                    "target_uv": target_uv,
                    "error_uv": decision.error_uv,
                    "max_jitter_px": decision.max_jitter_px,
                    "joint_step_proposal_rad": joint_step,
                    "hardware_command_sent": False,
                }
                log.write(json.dumps(record, ensure_ascii=False) + "\n")
                log.flush()
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("s"):
                    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
                    cv2.imwrite(str(args.output_dir / f"tracker_{stamp}.png"), view)
    finally:
        capture.release()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
