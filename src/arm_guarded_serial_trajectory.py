"""Pure helpers for guarded execution of sparse arm trajectories."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

from src.arm_joint_calibration import ArmJointCalibration


FRAME_HEADER = b"\x55\x55"
CMD_SERVO_MOVE = 0x03
SERVO_IDS = (1, 2, 3, 4, 5)
JOINT_NAMES = ("j1", "j2", "j3", "j4")

# Runtime hardware envelope. J3 is allowed to use the controller's full
# physical pulse range after operator validation; J4 remains narrow because its
# two-point mapping is still provisional.
CONSERVATIVE_PULSE_LIMITS = {
    1: (127, 903),
    2: (44, 717),
    3: (0, 1000),
    4: (200, 300),
    5: (212, 469),
}


def project_joint_trajectory_to_pulse_limits(
    status: Mapping[str, Any],
    calibration: ArmJointCalibration,
    *,
    gripper_state: str = "fully_open",
    pulse_limits: Mapping[int, tuple[int, int]] = CONSERVATIVE_PULSE_LIMITS,
    bisection_iterations: int = 32,
) -> dict[str, Any]:
    """Convert a sparse MoveIt path and stop exactly at the hardware boundary.

    MoveIt may produce a valid model-space endpoint that maps beyond a bus
    servo's pulse range. The returned path keeps every valid prefix point and
    inserts one interpolated joint-space point on the first invalid segment.
    This preserves the already collision-checked MoveIt segment while avoiding
    coarse truncation at the previous sparse waypoint.
    """
    if status.get("success") is not True or status.get("state") != "PLANNED":
        raise ValueError("planner status is not a successful PLANNED result")
    rows = status.get("execution_candidate_joint_positions_rad")
    if not isinstance(rows, list) or not rows:
        raise ValueError("planner status has no execution candidates")
    if bisection_iterations < 8:
        raise ValueError("bisection_iterations must be at least 8")

    def convert(row: Sequence[float]) -> tuple[dict[int, int] | None, str | None]:
        if not isinstance(row, (list, tuple)) or len(row) != len(JOINT_NAMES):
            return None, "candidate must contain j1-j4"
        joints = {name: float(value) for name, value in zip(JOINT_NAMES, row)}
        try:
            pulses = calibration.urdf_radians_to_pulses(
                joints,
                gripper_state=gripper_state,
            )
        except Exception as exc:
            return None, str(exc)
        errors = _pulse_limit_errors([pulses], pulse_limits)
        if errors:
            return None, errors[0]
        return pulses, None

    selected_rows: list[list[float]] = []
    selected_pulses: list[dict[int, int]] = []
    projected = False
    projection_fraction = 1.0
    boundary_reason = None

    for index, source_row in enumerate(rows):
        row = [float(value) for value in source_row]
        pulses, error = convert(row)
        if pulses is not None:
            selected_rows.append(row)
            selected_pulses.append(pulses)
            continue
        if not selected_rows:
            raise ValueError(f"trajectory starts outside hardware envelope: {error}")

        lower = selected_rows[-1]
        upper = row
        low_t = 0.0
        high_t = 1.0
        best_row = list(lower)
        best_pulses = dict(selected_pulses[-1])
        for _ in range(bisection_iterations):
            middle = (low_t + high_t) / 2.0
            candidate = [
                start + middle * (end - start)
                for start, end in zip(lower, upper)
            ]
            candidate_pulses, _ = convert(candidate)
            if candidate_pulses is None:
                high_t = middle
            else:
                low_t = middle
                best_row = candidate
                best_pulses = candidate_pulses

        if best_pulses != selected_pulses[-1]:
            selected_rows.append(best_row)
            selected_pulses.append(best_pulses)
        projected = True
        projection_fraction = low_t
        boundary_reason = f"candidate {index}: {error}"
        break

    return {
        "joint_positions_rad": selected_rows,
        "pulse_trajectory": selected_pulses,
        "source_candidate_points": len(rows),
        "selected_candidate_points": len(selected_rows),
        "exact_target_reached": not projected,
        "projected_to_hardware_boundary": projected,
        "projection_fraction_on_final_segment": projection_fraction,
        "boundary_reason": boundary_reason,
    }


def build_multi_servo_move_packet(
    pulses: Mapping[int, int],
    duration_ms: int,
) -> bytes:
    if set(pulses) != set(SERVO_IDS):
        raise ValueError("move packet requires servo IDs 1-5")
    if not 100 <= duration_ms <= 30_000:
        raise ValueError("duration_ms must be in [100, 30000]")

    frame = bytearray(FRAME_HEADER)
    frame.append(len(pulses) * 3 + 5)
    frame.append(CMD_SERVO_MOVE)
    frame.append(len(pulses))
    frame.extend(int(duration_ms).to_bytes(2, "little"))
    for servo_id in SERVO_IDS:
        pulse = int(pulses[servo_id])
        if not 0 <= pulse <= 1000:
            raise ValueError(f"servo {servo_id} pulse {pulse} outside [0, 1000]")
        frame.append(servo_id)
        frame.extend(pulse.to_bytes(2, "little"))
    return bytes(frame)


def latest_planner_status(path: Path | str) -> dict[str, Any]:
    lines = Path(path).read_text(encoding="utf-8", errors="replace").splitlines()
    for line in reversed(lines):
        start = line.find("{")
        if start < 0:
            continue
        try:
            data = json.loads(line[start:])
        except json.JSONDecodeError:
            continue
        if "execution_candidate_joint_positions_rad" in data:
            return data
    raise ValueError(f"no sparse planner status found in {path}")


def candidate_pulse_trajectory(
    status: Mapping[str, Any],
    calibration: ArmJointCalibration,
    *,
    gripper_state: str = "closed",
) -> list[dict[int, int]]:
    if status.get("success") is not True or status.get("state") != "PLANNED":
        raise ValueError("planner status is not a successful PLANNED result")
    rows = status.get("execution_candidate_joint_positions_rad")
    if not isinstance(rows, list) or not rows:
        raise ValueError("planner status has no execution candidates")

    result = []
    for index, row in enumerate(rows):
        if not isinstance(row, list) or len(row) != len(JOINT_NAMES):
            raise ValueError(f"candidate {index} must contain j1-j4")
        joints = {name: float(value) for name, value in zip(JOINT_NAMES, row)}
        result.append(
            calibration.urdf_radians_to_pulses(
                joints,
                gripper_state=gripper_state,
            )
        )
    return result


def maximum_pulse_delta(
    previous: Mapping[int, int],
    current: Mapping[int, int],
) -> int:
    return max(abs(int(current[servo_id]) - int(previous[servo_id])) for servo_id in SERVO_IDS)


def audit_pulse_trajectory(
    candidates: Sequence[Mapping[int, int]],
    current: Mapping[int, int],
    *,
    expected_waypoints: int = 8,
    start_index: int = 0,
    max_segments: int = 1,
    max_start_error_pulse: int = 20,
    max_waypoint_step_pulse: int = 100,
    pulse_limits: Mapping[int, tuple[int, int]] = CONSERVATIVE_PULSE_LIMITS,
) -> dict[str, Any]:
    errors: list[str] = []
    warnings: list[str] = []
    if len(candidates) != expected_waypoints:
        errors.append(
            f"expected {expected_waypoints} candidates, received {len(candidates)}"
        )
    if not 0 <= start_index < len(candidates):
        errors.append("start_index is outside the candidate trajectory")
        selected = list(candidates[:1])
    elif not 1 <= max_segments <= len(candidates) - start_index - 1:
        errors.append("max_segments exceeds the remaining candidate trajectory")
        selected = list(candidates[start_index : start_index + 1])
    else:
        selected = list(candidates[start_index : start_index + max_segments + 1])

    start_error = maximum_pulse_delta(current, selected[0]) if selected else 1001
    if start_error > max_start_error_pulse:
        errors.append(
            f"current pose differs from trajectory start by {start_error} pulses "
            f"(limit {max_start_error_pulse})"
        )

    selected_steps = [
        maximum_pulse_delta(previous, target)
        for previous, target in zip(selected, selected[1:])
    ]
    if selected_steps and max(selected_steps) > max_waypoint_step_pulse:
        errors.append(
            f"selected waypoint step {max(selected_steps)} exceeds "
            f"{max_waypoint_step_pulse} pulses"
        )

    selected_limit_errors = _pulse_limit_errors(selected, pulse_limits)
    errors.extend(selected_limit_errors)
    full_limit_errors = _pulse_limit_errors(candidates, pulse_limits)
    if full_limit_errors:
        warnings.append("full 8-point path exceeds current calibrated pulse envelope")

    return {
        "ready_for_operator_confirmation": not errors,
        "errors": errors,
        "warnings": warnings,
        "candidate_points": len(candidates),
        "start_index": start_index,
        "selected_segments": max_segments,
        "selected_candidate_points": len(selected),
        "current_pulses": {str(key): int(value) for key, value in current.items()},
        "selected_pulses": [
            {str(key): int(value) for key, value in point.items()} for point in selected
        ],
        "start_error_pulse": start_error,
        "max_start_error_pulse": max_start_error_pulse,
        "selected_step_deltas_pulse": selected_steps,
        "max_waypoint_step_pulse": max_waypoint_step_pulse,
        "selected_prefix_within_calibrated_envelope": not selected_limit_errors,
        "full_path_within_calibrated_envelope": not full_limit_errors,
        "full_path_limit_errors": full_limit_errors,
    }


def feedback_errors(
    measured: Mapping[int, int],
    target: Mapping[int, int],
) -> dict[int, int]:
    return {
        servo_id: abs(int(measured[servo_id]) - int(target[servo_id]))
        for servo_id in SERVO_IDS
    }


def _pulse_limit_errors(
    points: Iterable[Mapping[int, int]],
    pulse_limits: Mapping[int, tuple[int, int]],
) -> list[str]:
    errors = []
    for point_index, point in enumerate(points):
        for servo_id in SERVO_IDS:
            lower, upper = pulse_limits[servo_id]
            pulse = int(point[servo_id])
            if not lower <= pulse <= upper:
                errors.append(
                    f"candidate {point_index} servo {servo_id} pulse {pulse} "
                    f"outside calibrated [{lower}, {upper}]"
                )
    return errors
