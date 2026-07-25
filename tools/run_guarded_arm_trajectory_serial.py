#!/usr/bin/env python3
"""Audit or execute one conservative segment of an 8-point MoveIt trajectory.

Dry-run is the default and performs no serial I/O. Hardware mode is deliberately
limited to the first non-start waypoint and requires two explicit gates.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.arm_bus_servo_feedback import (  # noqa: E402
    HidRawPort,
    find_hiwonder_hidraw,
    read_positions,
)
from src.arm_guarded_serial_trajectory import (  # noqa: E402
    SERVO_IDS,
    audit_pulse_trajectory,
    build_multi_servo_move_packet,
    candidate_pulse_trajectory,
    feedback_errors,
    latest_planner_status,
)
from src.arm_joint_calibration import (  # noqa: E402
    DEFAULT_CONFIG,
    ArmJointCalibration,
)


CONFIRMATION = "I_AM_WATCHING_ARM_FIRST_SEGMENT"
DEFAULT_PLANNER_LOG = Path("/tmp/live_block_yz3_j4locked_preview.log")


def parse_current_pulses(value: str) -> dict[int, int]:
    parts = [part.strip() for part in value.split(",") if part.strip()]
    if all("=" in part for part in parts):
        result = {
            int(key.strip()): int(pulse.strip())
            for key, pulse in (part.split("=", 1) for part in parts)
        }
    else:
        if len(parts) != len(SERVO_IDS):
            raise argparse.ArgumentTypeError("current pulses require five comma-separated values")
        result = dict(zip(SERVO_IDS, (int(part) for part in parts)))
    if set(result) != set(SERVO_IDS):
        raise argparse.ArgumentTypeError("current pulses require servo IDs 1-5")
    if any(not 0 <= pulse <= 1000 for pulse in result.values()):
        raise argparse.ArgumentTypeError("current pulses must be in [0, 1000]")
    return result


def open_port(selected: str, baud: int, timeout_s: float):
    if selected == "auto":
        if Path("/dev/arm_hid").exists():
            selected = "/dev/arm_hid"
        elif Path("/dev/arm_bus").exists():
            selected = "/dev/arm_bus"
        else:
            selected = str(find_hiwonder_hidraw())
    if Path(selected).name.startswith("hidraw") or selected == "/dev/arm_hid":
        return selected, HidRawPort(selected)

    import serial

    return selected, serial.Serial(
        port=selected,
        baudrate=baud,
        timeout=min(timeout_s, 0.05),
        write_timeout=timeout_s,
    )


def feedback_bridge_pids() -> list[int]:
    completed = subprocess.run(
        ["pgrep", "-f", "run_arm_bus_servo_state_bridge.py"],
        check=False,
        capture_output=True,
        text=True,
    )
    return [int(line) for line in completed.stdout.splitlines() if line.strip().isdigit()]


def read_positions_with_retries(port, timeout_s: float, attempts: int):
    if attempts < 1:
        raise ValueError("read attempts must be positive")
    errors = []
    for attempt in range(1, attempts + 1):
        try:
            return read_positions(port, SERVO_IDS, timeout_s=timeout_s)
        except Exception as exc:
            errors.append(f"attempt {attempt}: {exc}")
            if attempt < attempts:
                time.sleep(0.1)
    raise RuntimeError("servo feedback failed after retries: " + "; ".join(errors))


def gripper_pre_open_targets(
    current: dict[int, int],
    *,
    half_open_pulse: int,
    fully_open_pulse: int,
    tolerance_pulse: int,
) -> list[tuple[str, dict[int, int]]]:
    if current[5] < fully_open_pulse - tolerance_pulse:
        raise ValueError(
            f"current gripper pulse {current[5]} is beyond calibrated fully-open "
            f"pulse {fully_open_pulse}"
        )
    targets = []
    if current[5] > half_open_pulse + tolerance_pulse:
        targets.append(("half_open", {**current, 5: half_open_pulse}))
    if current[5] > fully_open_pulse + tolerance_pulse:
        targets.append(("fully_open", {**current, 5: fully_open_pulse}))
    return targets


def write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


def apply_command_rate_gate(
    audit: dict[str, Any],
    *,
    duration_ms: int,
    max_rate_pulse_per_s: float,
) -> None:
    steps = audit.get("selected_step_deltas_pulse") or []
    rate = max(steps, default=0) / (duration_ms / 1000.0)
    audit["command_rate_pulse_per_s"] = round(rate, 3)
    audit["max_command_rate_pulse_per_s"] = max_rate_pulse_per_s
    audit["command_rate_within_limit"] = rate <= max_rate_pulse_per_s
    if rate > max_rate_pulse_per_s:
        audit["errors"].append(
            f"command rate {rate:.1f} exceeds "
            f"{max_rate_pulse_per_s:.1f} pulses/s"
        )
        audit["ready_for_operator_confirmation"] = False


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--planner-log", type=Path, default=DEFAULT_PLANNER_LOG)
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--current-pulses", type=parse_current_pulses)
    parser.add_argument("--expected-waypoints", type=int, default=8)
    parser.add_argument("--start-index", type=int, default=0)
    parser.add_argument("--max-segments", type=int, default=1)
    parser.add_argument("--duration-ms", type=int, default=1500)
    parser.add_argument("--settle-ms", type=int, default=350)
    parser.add_argument("--gripper-duration-ms", type=int, default=1000)
    parser.add_argument("--max-start-error-pulse", type=int, default=20)
    parser.add_argument("--max-waypoint-step-pulse", type=int, default=100)
    parser.add_argument("--max-command-rate-pulse-per-s", type=float, default=80.0)
    parser.add_argument("--feedback-tolerance-pulse", type=int, default=20)
    parser.add_argument("--port", default="auto")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--timeout-s", type=float, default=0.3)
    parser.add_argument("--read-attempts", type=int, default=3)
    parser.add_argument("--enable-hardware-write", action="store_true")
    parser.add_argument("--acknowledge-provisional-calibration", action="store_true")
    parser.add_argument("--close-gripper-at-end", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "outputs" / "arm_guarded_serial" / "latest.json",
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.max_segments < 1:
        raise SystemExit("max-segments must be positive")
    if args.duration_ms < 700:
        raise SystemExit("duration-ms must be at least 700")
    if args.gripper_duration_ms < 800:
        raise SystemExit("gripper-duration-ms must be at least 800")

    calibration = ArmJointCalibration.from_file(args.calibration)
    status = latest_planner_status(args.planner_log)
    gripper_states = calibration.data["gripper"]["states"]
    half_open_pulse = int(gripper_states["half_open"])
    fully_open_pulse = int(gripper_states["fully_open"])
    closed_pulse = int(gripper_states["closed"])
    conversion_error = None
    try:
        candidates = candidate_pulse_trajectory(
            status,
            calibration,
            gripper_state="fully_open",
        )
    except Exception as exc:
        candidates = []
        conversion_error = str(exc)

    hardware_requested = bool(args.enable_hardware_write)
    report: dict[str, Any] = {
        "timestamp": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "mode": "hardware_guarded_segments" if hardware_requested else "dry_run",
        "planner_log": str(args.planner_log),
        "planner_target_xyz_m": status.get("target_xyz_m"),
        "planner_candidate_points": status.get("execution_candidate_points"),
        "duration_ms": args.duration_ms,
        "settle_ms": args.settle_ms,
        "gripper_pre_open": {
            "required": True,
            "half_open_pulse": half_open_pulse,
            "fully_open_pulse": fully_open_pulse,
            "duration_ms_per_stage": args.gripper_duration_ms,
        },
        "close_gripper_at_end": args.close_gripper_at_end,
        "hardware_commands_sent": 0,
        "hardware_executed": False,
        "conversion_error": conversion_error,
        "events": [],
    }
    if conversion_error:
        report["status"] = "blocked_conversion"
        write_json(args.output, report)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 2

    if not hardware_requested:
        if args.current_pulses is None:
            raise SystemExit("dry-run requires --current-pulses")
        pre_open_targets = gripper_pre_open_targets(
            args.current_pulses,
            half_open_pulse=half_open_pulse,
            fully_open_pulse=fully_open_pulse,
            tolerance_pulse=args.feedback_tolerance_pulse,
        )
        report["gripper_pre_open"]["targets"] = [
            {
                "stage": stage_name,
                "pulses": {str(key): value for key, value in target.items()},
            }
            for stage_name, target in pre_open_targets
        ]
        post_open_current = {**args.current_pulses, 5: fully_open_pulse}
        audit = audit_pulse_trajectory(
            candidates,
            post_open_current,
            expected_waypoints=args.expected_waypoints,
            start_index=args.start_index,
            max_segments=args.max_segments,
            max_start_error_pulse=args.max_start_error_pulse,
            max_waypoint_step_pulse=args.max_waypoint_step_pulse,
        )
        apply_command_rate_gate(
            audit,
            duration_ms=args.duration_ms,
            max_rate_pulse_per_s=args.max_command_rate_pulse_per_s,
        )
        report["audit"] = audit
        report["status"] = (
            "ready_for_operator_confirmation"
            if audit["ready_for_operator_confirmation"]
            else "blocked_audit"
        )
        write_json(args.output, report)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0 if audit["ready_for_operator_confirmation"] else 2

    if args.confirm != CONFIRMATION:
        raise SystemExit(f"hardware write requires --confirm {CONFIRMATION}")
    if not args.acknowledge_provisional_calibration:
        raise SystemExit("hardware write requires --acknowledge-provisional-calibration")
    bridge_pids = feedback_bridge_pids()
    if bridge_pids:
        raise SystemExit(
            "stop run_arm_bus_servo_state_bridge.py before hardware write; "
            f"active PIDs={bridge_pids}"
        )

    selected_port, port = open_port(args.port, args.baud, args.timeout_s)
    report["serial_port"] = selected_port
    try:
        before = read_positions_with_retries(
            port,
            timeout_s=args.timeout_s,
            attempts=args.read_attempts,
        ).positions
        pre_open_targets = gripper_pre_open_targets(
            before,
            half_open_pulse=half_open_pulse,
            fully_open_pulse=fully_open_pulse,
            tolerance_pulse=args.feedback_tolerance_pulse,
        )
        report["gripper_pre_open"]["targets"] = [
            {
                "stage": stage_name,
                "pulses": {str(key): value for key, value in target.items()},
            }
            for stage_name, target in pre_open_targets
        ]
        current = before
        for stage_name, target in pre_open_targets:
            frame = build_multi_servo_move_packet(target, args.gripper_duration_ms)
            written = port.write(frame)
            if written != len(frame):
                raise IOError(f"short gripper serial write: {written}/{len(frame)}")
            port.flush()
            report["hardware_commands_sent"] += 1
            time.sleep((args.gripper_duration_ms + args.settle_ms) / 1000.0)
            current = read_positions_with_retries(
                port,
                timeout_s=args.timeout_s,
                attempts=args.read_attempts,
            ).positions
            stage_errors = feedback_errors(current, target)
            report["events"].append(
                {
                    "event": f"gripper_{stage_name}_feedback",
                    "target_pulse": target[5],
                    "measured_pulse": current[5],
                    "absolute_error_pulse": stage_errors[5],
                }
            )
            if stage_errors[5] > args.feedback_tolerance_pulse:
                raise RuntimeError(
                    f"gripper {stage_name} error {stage_errors[5]} exceeds "
                    f"{args.feedback_tolerance_pulse} pulses"
                )

        audit = audit_pulse_trajectory(
            candidates,
            current,
            expected_waypoints=args.expected_waypoints,
            start_index=args.start_index,
            max_segments=args.max_segments,
            max_start_error_pulse=args.max_start_error_pulse,
            max_waypoint_step_pulse=args.max_waypoint_step_pulse,
        )
        apply_command_rate_gate(
            audit,
            duration_ms=args.duration_ms,
            max_rate_pulse_per_s=args.max_command_rate_pulse_per_s,
        )
        report["audit"] = audit
        if not audit["ready_for_operator_confirmation"]:
            report["status"] = "blocked_live_audit"
            write_json(args.output, report)
            print(json.dumps(report, ensure_ascii=False, indent=2))
            return 2

        return_code = 0
        for candidate_index in range(
            args.start_index + 1,
            args.start_index + args.max_segments + 1,
        ):
            target = candidates[candidate_index]
            frame = build_multi_servo_move_packet(target, args.duration_ms)
            written = port.write(frame)
            if written != len(frame):
                raise IOError(f"short serial write: {written}/{len(frame)}")
            port.flush()
            report["hardware_commands_sent"] += 1
            report["events"].append(
                {
                    "event": "segment_sent",
                    "candidate_index": candidate_index,
                    "target_pulses": {
                        str(key): value for key, value in target.items()
                    },
                    "frame_hex": frame.hex(),
                }
            )
            time.sleep((args.duration_ms + args.settle_ms) / 1000.0)

            after = read_positions_with_retries(
                port,
                timeout_s=args.timeout_s,
                attempts=args.read_attempts,
            ).positions
            current = after
            errors = feedback_errors(after, target)
            max_error = max(errors.values())
            report["events"].append(
                {
                    "event": "segment_feedback",
                    "candidate_index": candidate_index,
                    "measured_pulses": {
                        str(key): value for key, value in after.items()
                    },
                    "absolute_errors_pulse": {
                        str(key): value for key, value in errors.items()
                    },
                    "max_error_pulse": max_error,
                }
            )
            if max_error > args.feedback_tolerance_pulse:
                report["status"] = "stopped_feedback_error"
                report["hardware_executed"] = False
                return_code = 3
                break
        else:
            report["status"] = "selected_segments_verified_hold"
            report["hardware_executed"] = True
            if args.close_gripper_at_end:
                close_targets = [
                    ("half_closed", {**current, 5: half_open_pulse}),
                    ("closed", {**current, 5: closed_pulse}),
                ]
                report["gripper_close_targets"] = [
                    {
                        "stage": stage_name,
                        "pulses": {
                            str(key): value for key, value in target.items()
                        },
                    }
                    for stage_name, target in close_targets
                ]
                for stage_name, target in close_targets:
                    frame = build_multi_servo_move_packet(
                        target,
                        args.gripper_duration_ms,
                    )
                    written = port.write(frame)
                    if written != len(frame):
                        raise IOError(
                            f"short gripper close serial write: {written}/{len(frame)}"
                        )
                    port.flush()
                    report["hardware_commands_sent"] += 1
                    time.sleep(
                        (args.gripper_duration_ms + args.settle_ms) / 1000.0
                    )
                    current = read_positions_with_retries(
                        port,
                        timeout_s=args.timeout_s,
                        attempts=args.read_attempts,
                    ).positions
                    stage_error = abs(current[5] - target[5])
                    report["events"].append(
                        {
                            "event": f"gripper_{stage_name}_feedback",
                            "target_pulse": target[5],
                            "measured_pulse": current[5],
                            "absolute_error_pulse": stage_error,
                        }
                    )
                    if stage_error > args.feedback_tolerance_pulse:
                        report["status"] = "stopped_gripper_close_error"
                        report["hardware_executed"] = False
                        return_code = 3
                        break
    except Exception as exc:
        report["status"] = "stopped_exception"
        report["error"] = str(exc)
        return_code = 4
    finally:
        port.close()

    write_json(args.output, report)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return return_code


if __name__ == "__main__":
    raise SystemExit(main())
