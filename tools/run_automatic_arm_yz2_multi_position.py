#!/usr/bin/env python3
"""Automatically plan and execute repeated Y/Z 2 cm arm approach trials.

The process runs entirely on Ubuntu after startup: it waits for a stable block,
plans in MoveIt, projects the path to the bus-servo hardware envelope, executes
overlapping short segments, verifies feedback, returns along the same path,
closes the gripper at Home, and waits for the block to move before repeating.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from statistics import median
from typing import Any, Mapping, Sequence

import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.arm_guarded_serial_trajectory import (  # noqa: E402
    CONSERVATIVE_PULSE_LIMITS,
    SERVO_IDS,
    audit_pulse_trajectory,
    build_multi_servo_move_packet,
    feedback_errors,
    latest_planner_status,
    project_joint_trajectory_to_pulse_limits,
)
from src.arm_joint_calibration import ArmJointCalibration  # noqa: E402
from tools.run_guarded_arm_trajectory_serial import (  # noqa: E402
    gripper_pre_open_targets,
    open_port,
    read_positions_with_retries,
)
from tools.run_live_block_rear_approach_preview import HOME, tcp_point  # noqa: E402


JOINT_NAMES = ("j1", "j2", "j3", "j4")


def write_json(path: Path, payload: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, default=str) + "\n",
        encoding="utf-8",
    )


def point_distance(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt(sum((float(x) - float(y)) ** 2 for x, y in zip(a, b)))


def stop_processes_containing(fragment: str) -> list[int]:
    completed = subprocess.run(
        ["pgrep", "-f", fragment],
        check=False,
        capture_output=True,
        text=True,
    )
    stopped = []
    for line in completed.stdout.splitlines():
        if not line.strip().isdigit():
            continue
        pid = int(line)
        if pid == os.getpid():
            continue
        try:
            os.kill(pid, signal.SIGTERM)
            stopped.append(pid)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + 2.0
    while stopped and time.monotonic() < deadline:
        stopped = [pid for pid in stopped if Path(f"/proc/{pid}").exists()]
        time.sleep(0.05)
    return stopped


class ObservationNode(Node):
    def __init__(self, point_topic: str) -> None:
        super().__init__("automatic_arm_yz2_multi_position")
        self.points: deque[tuple[float, float, float]] = deque(maxlen=60)
        self.latest_joints: dict[str, float] = {}
        self.create_subscription(PointStamped, point_topic, self.on_point, 20)
        self.create_subscription(JointState, "/joint_states", self.on_joint_state, 20)

    def on_point(self, msg: PointStamped) -> None:
        self.points.append((msg.point.x, msg.point.y, msg.point.z))

    def on_joint_state(self, msg: JointState) -> None:
        for name, value in zip(msg.name, msg.position):
            if name in JOINT_NAMES:
                self.latest_joints[name] = float(value)

    def wait_for_stable_block(
        self,
        *,
        samples: int,
        max_span_m: float,
        timeout_s: float,
        previous: Sequence[float] | None = None,
        move_threshold_m: float = 0.0,
    ) -> tuple[float, float, float]:
        self.points.clear()
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if len(self.points) < samples:
                continue
            rows = list(self.points)[-samples:]
            center = tuple(median(row[index] for row in rows) for index in range(3))
            span = max(point_distance(row, center) for row in rows)
            moved = previous is None or point_distance(center, previous) >= move_threshold_m
            if span <= max_span_m and moved:
                return center
        raise TimeoutError("stable moved block was not observed before timeout")

    def wait_for_home(self, *, tolerance_rad: float, timeout_s: float) -> dict[str, float]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if set(self.latest_joints) != set(JOINT_NAMES):
                continue
            error = max(
                abs(self.latest_joints[name] - float(HOME[name]))
                for name in JOINT_NAMES
            )
            if error <= tolerance_rad:
                return dict(self.latest_joints)
        raise TimeoutError("arm is not at the verified Home pose")


class SmoothHardwareExecutor:
    def __init__(self, args: argparse.Namespace, calibration: ArmJointCalibration) -> None:
        self.args = args
        self.calibration = calibration

    def _write_and_wait(self, port, target: Mapping[int, int], duration_ms: int) -> None:
        frame = build_multi_servo_move_packet(target, duration_ms)
        written = port.write(frame)
        if written != len(frame):
            raise IOError(f"short hardware write: {written}/{len(frame)}")
        port.flush()

    @staticmethod
    def _with_gripper(
        path: Sequence[Mapping[int, int]], pulse: int
    ) -> list[dict[int, int]]:
        return [{**point, 5: int(pulse)} for point in path]

    def _interpolate_pulses(
        self,
        start: Mapping[int, int],
        target: Mapping[int, int],
    ) -> list[dict[int, int]]:
        maximum = max(abs(int(target[key]) - int(start[key])) for key in SERVO_IDS)
        rate_step = max(
            1,
            math.floor(
                self.args.max_command_rate_pulse_per_s
                * self.args.command_interval_ms
                / 1000.0
            ),
        )
        step_limit = min(self.args.max_waypoint_step_pulse, rate_step)
        segments = max(1, math.ceil(maximum / step_limit))
        return [
            {
                key: round(
                    int(start[key])
                    + index * (int(target[key]) - int(start[key])) / segments
                )
                for key in SERVO_IDS
            }
            for index in range(segments + 1)
        ]

    def _densify_path(
        self, path: Sequence[Mapping[int, int]]
    ) -> list[dict[int, int]]:
        if not path:
            raise ValueError("hardware path is empty")
        dense = [{key: int(path[0][key]) for key in SERVO_IDS}]
        for target in path[1:]:
            dense.extend(self._interpolate_pulses(dense[-1], target)[1:])
        return dense

    def _move_gripper(
        self,
        port,
        current: Mapping[int, int],
        pulse: int,
        *,
        label: str,
        tolerance: int | None = None,
    ) -> tuple[dict[int, int], dict[str, Any]]:
        target = {**current, 5: int(pulse)}
        self._write_and_wait(port, target, self.args.gripper_duration_ms)
        time.sleep(self.args.gripper_duration_ms / 1000.0)
        measured = read_positions_with_retries(
            port,
            timeout_s=self.args.timeout_s,
            attempts=self.args.read_attempts,
        ).positions
        error = abs(int(measured[5]) - int(pulse))
        if tolerance is not None and error > tolerance:
            raise RuntimeError(f"gripper {label} feedback error {error}")
        return dict(measured), {
            "event": f"gripper_{label}",
            "target_pulse": int(pulse),
            "measured_pulses": measured,
            "absolute_error_pulse": error,
        }

    def _execute_path(
        self,
        port,
        path: Sequence[Mapping[int, int]],
        current: Mapping[int, int],
        *,
        label: str,
    ) -> tuple[dict[int, int], list[dict[str, Any]]]:
        if not path:
            raise ValueError("hardware path is empty")
        normalized = [
            {key: int(point[key]) for key in SERVO_IDS}
            for point in path
        ]
        start_error = max(
            abs(int(current[key]) - normalized[0][key]) for key in SERVO_IDS
        )
        if start_error > self.args.max_start_error_pulse:
            raise RuntimeError(
                f"current pose differs from trajectory start by {start_error} pulses "
                f"(limit {self.args.max_start_error_pulse})"
            )
        if start_error:
            normalized.insert(
                0, {key: int(current[key]) for key in SERVO_IDS}
            )
        path = self._densify_path(normalized)
        audit = audit_pulse_trajectory(
            path,
            current,
            expected_waypoints=len(path),
            max_segments=len(path) - 1,
            max_start_error_pulse=self.args.max_start_error_pulse,
            max_waypoint_step_pulse=self.args.max_waypoint_step_pulse,
        )
        steps = audit["selected_step_deltas_pulse"]
        rate = max(steps, default=0) / (self.args.command_interval_ms / 1000.0)
        if not audit["ready_for_operator_confirmation"]:
            raise RuntimeError(f"automatic path audit failed: {audit['errors']}")
        if rate > self.args.max_command_rate_pulse_per_s:
            raise RuntimeError(
                f"automatic command rate {rate:.1f} exceeds "
                f"{self.args.max_command_rate_pulse_per_s:.1f} pulses/s"
            )

        events: list[dict[str, Any]] = [
            {
                "event": f"{label}_audit",
                "audit": audit,
                "command_rate_pulse_per_s": round(rate, 3),
            }
        ]
        last_feedback = dict(current)
        for index, target in enumerate(path[1:], start=1):
            self._write_and_wait(port, target, self.args.segment_duration_ms)
            events.append(
                {
                    "event": f"{label}_segment_sent",
                    "index": index,
                    "target_pulses": dict(target),
                }
            )
            time.sleep(self.args.command_interval_ms / 1000.0)
            checkpoint = index % self.args.feedback_stride == 0
            final = index == len(path) - 1
            if checkpoint or final:
                remaining_ms = max(
                    0,
                    self.args.segment_duration_ms - self.args.command_interval_ms,
                )
                if remaining_ms:
                    time.sleep(remaining_ms / 1000.0)
                measured = read_positions_with_retries(
                    port,
                    timeout_s=self.args.timeout_s,
                    attempts=self.args.read_attempts,
                ).positions
                errors = feedback_errors(measured, target)
                maximum = max(errors.values())
                tolerance = (
                    self.args.final_feedback_tolerance_pulse
                    if final
                    else self.args.checkpoint_feedback_tolerance_pulse
                )
                events.append(
                    {
                        "event": f"{label}_feedback",
                        "index": index,
                        "measured_pulses": measured,
                        "absolute_errors_pulse": errors,
                        "max_error_pulse": maximum,
                        "tolerance_pulse": tolerance,
                    }
                )
                if maximum > tolerance:
                    raise RuntimeError(
                        f"{label} feedback error {maximum} exceeds {tolerance}"
                    )
                last_feedback = dict(measured)
        return last_feedback, events

    def execute_cycle(
        self,
        path: Sequence[Mapping[int, int]],
    ) -> dict[str, Any]:
        stop_processes_containing("run_arm_bus_servo_state_bridge.py")
        selected_port, port = open_port(
            self.args.port,
            self.args.baud,
            self.args.timeout_s,
        )
        report: dict[str, Any] = {
            "serial_port": selected_port,
            "hardware_executed": False,
            "events": [],
        }
        try:
            current = read_positions_with_retries(
                port,
                timeout_s=self.args.timeout_s,
                attempts=self.args.read_attempts,
            ).positions
            states = self.calibration.data["gripper"]["states"]
            for stage, target in gripper_pre_open_targets(
                current,
                half_open_pulse=int(states["half_open"]),
                fully_open_pulse=int(states["fully_open"]),
                tolerance_pulse=self.args.final_feedback_tolerance_pulse,
            ):
                self._write_and_wait(port, target, self.args.gripper_duration_ms)
                time.sleep(self.args.gripper_duration_ms / 1000.0)
                current = read_positions_with_retries(
                    port,
                    timeout_s=self.args.timeout_s,
                    attempts=self.args.read_attempts,
                ).positions
                report["events"].append(
                    {"event": f"gripper_{stage}", "measured_pulses": current}
                )

            current, approach_events = self._execute_path(
                port,
                path,
                current,
                label="approach",
            )
            report["events"].extend(approach_events)
            time.sleep(self.args.endpoint_hold_ms / 1000.0)

            if self.args.task_mode == "pick_place":
                current, event = self._move_gripper(
                    port,
                    current,
                    int(states["half_open"]),
                    label="grasp_half_close",
                    tolerance=self.args.checkpoint_feedback_tolerance_pulse,
                )
                report["events"].append(event)
                current, event = self._move_gripper(
                    port,
                    current,
                    int(states["closed"]),
                    label="grasp_hold",
                    tolerance=None,
                )
                report["events"].append(event)
                held_pulse = int(current[5])
                if held_pulse < self.args.min_grasp_hold_pulse:
                    raise RuntimeError(
                        f"grasp hold pulse {held_pulse} is below "
                        f"{self.args.min_grasp_hold_pulse}"
                    )

                lift_index = max(1, len(path) - 1 - self.args.lift_waypoints)
                lift = self._with_gripper(
                    list(reversed(path[lift_index:])), held_pulse
                )
                current, events = self._execute_path(
                    port,
                    lift,
                    current,
                    label="lift",
                )
                report["events"].extend(events)

                side_target = {**current, 1: self.args.roadside_j1_pulse}
                transfer = self._interpolate_pulses(current, side_target)
                current, events = self._execute_path(
                    port,
                    transfer,
                    current,
                    label="transfer_to_roadside",
                )
                report["events"].extend(events)

                place = [
                    {**point, 1: self.args.roadside_j1_pulse, 5: held_pulse}
                    for point in path[lift_index:]
                ]
                current, events = self._execute_path(
                    port,
                    place,
                    current,
                    label="lower_to_place",
                )
                report["events"].extend(events)

                current, event = self._move_gripper(
                    port,
                    current,
                    int(states["half_open"]),
                    label="release_half_open",
                    tolerance=self.args.checkpoint_feedback_tolerance_pulse,
                )
                report["events"].append(event)
                current, event = self._move_gripper(
                    port,
                    current,
                    int(states["fully_open"]),
                    label="release_open",
                    tolerance=self.args.final_feedback_tolerance_pulse,
                )
                report["events"].append(event)

                retreat = self._with_gripper(list(reversed(place)), int(current[5]))
                current, events = self._execute_path(
                    port,
                    retreat,
                    current,
                    label="retreat_from_place",
                )
                report["events"].extend(events)

                lift_home_yaw = {
                    **current,
                    1: int(path[lift_index][1]),
                    5: int(current[5]),
                }
                transfer_back = self._interpolate_pulses(current, lift_home_yaw)
                current, events = self._execute_path(
                    port,
                    transfer_back,
                    current,
                    label="transfer_yaw_home",
                )
                report["events"].extend(events)

                return_home = self._with_gripper(
                    list(reversed(path[: lift_index + 1])), int(current[5])
                )
                current, return_events = self._execute_path(
                    port,
                    return_home,
                    current,
                    label="return_home",
                )
                report["events"].extend(return_events)
            else:
                reverse = list(reversed(path))
                current, return_events = self._execute_path(
                    port,
                    reverse,
                    current,
                    label="return_home",
                )
                report["events"].extend(return_events)

            for stage, pulse in (
                ("half_closed", int(states["half_open"])),
                ("closed", int(states["closed"])),
            ):
                target = {**current, 5: pulse}
                self._write_and_wait(port, target, self.args.gripper_duration_ms)
                time.sleep(self.args.gripper_duration_ms / 1000.0)
                current = read_positions_with_retries(
                    port,
                    timeout_s=self.args.timeout_s,
                    attempts=self.args.read_attempts,
                ).positions
                error = abs(current[5] - pulse)
                report["events"].append(
                    {
                        "event": f"gripper_{stage}",
                        "measured_pulses": current,
                        "absolute_error_pulse": error,
                    }
                )
                if error > self.args.final_feedback_tolerance_pulse:
                    raise RuntimeError(f"gripper {stage} feedback error {error}")

            report["hardware_executed"] = True
            report["status"] = (
                "pick_place_verified_returned_home"
                if self.args.task_mode == "pick_place"
                else "approach_verified_returned_home"
            )
            report["final_feedback_pulses"] = current
        except Exception as exc:
            report["status"] = "stopped_exception"
            report["error"] = str(exc)
            raise
        finally:
            port.close()
        return report

    def resume_pick_place_from_grasp(
        self,
        planned_path: Sequence[Mapping[int, int]],
    ) -> dict[str, Any]:
        """Finish a guarded pick/place cycle from a verified grasp pose."""
        stop_processes_containing("run_arm_bus_servo_state_bridge.py")
        selected_port, port = open_port(
            self.args.port,
            self.args.baud,
            self.args.timeout_s,
        )
        report: dict[str, Any] = {
            "serial_port": selected_port,
            "hardware_executed": False,
            "events": [],
        }
        try:
            current = read_positions_with_retries(
                port,
                timeout_s=self.args.timeout_s,
                attempts=self.args.read_attempts,
            ).positions
            path = [
                {int(key): int(value) for key, value in point.items()}
                for point in planned_path
            ]
            nearest_error, nearest_index = min(
                (
                    max(abs(current[key] - point[key]) for key in (1, 2, 3, 4)),
                    index,
                )
                for index, point in enumerate(path)
            )
            if nearest_error > self.args.resume_match_tolerance_pulse:
                raise RuntimeError(
                    f"current grasp pose is {nearest_error} pulses from the planned path"
                )
            if nearest_index < self.args.lift_waypoints:
                raise RuntimeError("matched grasp pose does not leave enough lift path")

            held_pulse = int(current[5])
            if held_pulse < self.args.min_grasp_hold_pulse:
                raise RuntimeError(
                    f"current gripper pulse {held_pulse} does not indicate a grasp"
                )
            path = path[: nearest_index + 1]
            lift_index = max(1, len(path) - 1 - self.args.lift_waypoints)
            report["events"].append(
                {
                    "event": "resume_grasp_match",
                    "measured_pulses": current,
                    "path_index": nearest_index,
                    "max_match_error_pulse": nearest_error,
                    "held_gripper_pulse": held_pulse,
                }
            )

            lift = self._with_gripper(list(reversed(path[lift_index:])), held_pulse)
            current, events = self._execute_path(port, lift, current, label="lift")
            report["events"].extend(events)

            side_target = {**current, 1: self.args.roadside_j1_pulse}
            transfer = self._interpolate_pulses(current, side_target)
            current, events = self._execute_path(
                port, transfer, current, label="transfer_to_roadside"
            )
            report["events"].extend(events)

            place = [
                {**point, 1: self.args.roadside_j1_pulse, 5: held_pulse}
                for point in path[lift_index:]
            ]
            current, events = self._execute_path(
                port, place, current, label="lower_to_place"
            )
            report["events"].extend(events)

            states = self.calibration.data["gripper"]["states"]
            for label, pulse, tolerance in (
                (
                    "release_half_open",
                    int(states["half_open"]),
                    self.args.checkpoint_feedback_tolerance_pulse,
                ),
                (
                    "release_open",
                    int(states["fully_open"]),
                    self.args.final_feedback_tolerance_pulse,
                ),
            ):
                current, event = self._move_gripper(
                    port, current, pulse, label=label, tolerance=tolerance
                )
                report["events"].append(event)

            retreat = self._with_gripper(list(reversed(place)), int(current[5]))
            current, events = self._execute_path(
                port, retreat, current, label="retreat_from_place"
            )
            report["events"].extend(events)

            home_yaw = {**current, 1: int(path[lift_index][1])}
            current, events = self._execute_path(
                port,
                self._interpolate_pulses(current, home_yaw),
                current,
                label="transfer_yaw_home",
            )
            report["events"].extend(events)

            return_home = self._with_gripper(
                list(reversed(path[: lift_index + 1])), int(current[5])
            )
            current, events = self._execute_path(
                port, return_home, current, label="return_home"
            )
            report["events"].extend(events)

            for label, pulse in (
                ("home_half_closed", int(states["half_open"])),
                ("home_closed", int(states["closed"])),
            ):
                current, event = self._move_gripper(
                    port,
                    current,
                    pulse,
                    label=label,
                    tolerance=self.args.final_feedback_tolerance_pulse,
                )
                report["events"].append(event)

            report.update(
                {
                    "hardware_executed": True,
                    "status": "resumed_pick_place_verified_returned_home",
                    "final_feedback_pulses": current,
                }
            )
            return report
        except Exception as exc:
            report["status"] = "stopped_exception"
            report["error"] = str(exc)
            raise
        finally:
            port.close()


def start_feedback_bridge(args: argparse.Namespace, output_dir: Path) -> subprocess.Popen:
    log = output_dir / "feedback_bridge.log"
    stream = log.open("ab")
    return subprocess.Popen(
        [
            sys.executable,
            str(ROOT / "tools" / "run_arm_bus_servo_state_bridge.py"),
            "--port",
            args.port,
            "--rate",
            "8",
            "--timeout",
            str(args.timeout_s),
            "--joint-state-topic",
            "/joint_states",
        ],
        stdout=stream,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )


def plan_once(
    args: argparse.Namespace,
    trial_dir: Path,
) -> tuple[dict[str, Any], subprocess.Popen]:
    planner_log = trial_dir / "planner.log"
    stream = planner_log.open("wb")
    process = subprocess.Popen(
        [
            sys.executable,
            str(ROOT / "tools" / "run_live_block_rear_approach_preview.py"),
            "--no-use-detection-tcp-calibration",
            "--offset-x-m",
            str(args.offset_x_m),
            "--offset-y-m",
            str(args.offset_y_m),
            "--offset-z-m",
            str(args.offset_z_m),
            "--lock-j4",
            "--execution-waypoints",
            str(args.execution_waypoints),
            "--execution-max-joint-step-rad",
            str(args.execution_max_joint_step_rad),
            "--position-tolerance-m",
            str(args.position_tolerance_m),
            "--attempts",
            str(args.planning_attempts),
            "--allowed-planning-time-s",
            str(args.allowed_planning_time_s),
            "--min-replan-period-s",
            "2.0",
            "--replan-distance-m",
            str(args.replan_distance_m),
        ],
        stdout=stream,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    deadline = time.monotonic() + args.planner_timeout_s
    last_status = None
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"planner exited with code {process.returncode}")
        try:
            last_status = latest_planner_status(planner_log)
        except (FileNotFoundError, ValueError):
            time.sleep(0.2)
            continue
        if last_status.get("success") is True and last_status.get("state") == "PLANNED":
            return last_status, process
        time.sleep(0.2)
    raise TimeoutError(f"MoveIt did not produce a plan; last_status={last_status}")


def terminate_process(process: subprocess.Popen | None) -> None:
    if process is None or process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=2.0)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=2.0)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--enable-hardware", action="store_true")
    parser.add_argument("--acknowledge-j3-physical-range", action="store_true")
    parser.add_argument(
        "--task-mode",
        choices=("approach_return", "pick_place"),
        default="approach_return",
    )
    parser.add_argument("--acknowledge-soft-block-pick-place", action="store_true")
    parser.add_argument(
        "--resume-grasp-run",
        type=Path,
        help="resume from a grasp pose using trial_001/projected_trajectory.json",
    )
    parser.add_argument("--max-trials", type=int, default=0, help="0 runs until stopped")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "outputs" / "arm_auto_yz2")
    parser.add_argument("--point-topic", default="/detected_block/point")
    parser.add_argument("--offset-x-m", type=float, default=0.0)
    parser.add_argument("--offset-y-m", type=float, default=-0.02)
    parser.add_argument("--offset-z-m", type=float, default=0.02)
    parser.add_argument("--stable-samples", type=int, default=12)
    parser.add_argument("--stable-max-span-m", type=float, default=0.006)
    parser.add_argument("--target-move-threshold-m", type=float, default=0.025)
    parser.add_argument("--observation-timeout-s", type=float, default=3600.0)
    parser.add_argument("--home-tolerance-rad", type=float, default=0.12)
    parser.add_argument("--execution-waypoints", type=int, default=48)
    parser.add_argument("--execution-max-joint-step-rad", type=float, default=0.12)
    parser.add_argument("--position-tolerance-m", type=float, default=0.006)
    parser.add_argument("--planning-attempts", type=int, default=20)
    parser.add_argument("--allowed-planning-time-s", type=float, default=4.0)
    parser.add_argument("--planner-timeout-s", type=float, default=20.0)
    parser.add_argument("--replan-distance-m", type=float, default=0.008)
    parser.add_argument("--segment-duration-ms", type=int, default=350)
    parser.add_argument("--command-interval-ms", type=int, default=250)
    parser.add_argument("--feedback-stride", type=int, default=4)
    parser.add_argument("--checkpoint-feedback-tolerance-pulse", type=int, default=35)
    parser.add_argument("--final-feedback-tolerance-pulse", type=int, default=20)
    parser.add_argument("--max-start-error-pulse", type=int, default=25)
    parser.add_argument("--max-waypoint-step-pulse", type=int, default=45)
    parser.add_argument("--max-command-rate-pulse-per-s", type=float, default=120.0)
    parser.add_argument("--endpoint-hold-ms", type=int, default=600)
    parser.add_argument("--gripper-duration-ms", type=int, default=800)
    parser.add_argument("--min-grasp-hold-pulse", type=int, default=330)
    parser.add_argument("--resume-match-tolerance-pulse", type=int, default=25)
    parser.add_argument("--lift-waypoints", type=int, default=8)
    parser.add_argument("--roadside-j1-pulse", type=int, default=650)
    parser.add_argument("--port", default="/dev/arm_hid")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--timeout-s", type=float, default=0.3)
    parser.add_argument("--read-attempts", type=int, default=3)
    parser.add_argument(
        "--no-feedback-bridge",
        action="store_true",
        help=(
            "Do not leave the read-only servo feedback bridge running after the "
            "cycle. The 57-step handoff uses this to preserve exclusive serial ownership."
        ),
    )
    return parser


def validate_args(args: argparse.Namespace) -> None:
    if not args.enable_hardware:
        raise SystemExit("automatic cycle requires --enable-hardware")
    if not args.acknowledge_j3_physical_range:
        raise SystemExit("automatic cycle requires --acknowledge-j3-physical-range")
    if args.task_mode == "pick_place" and not args.acknowledge_soft_block_pick_place:
        raise SystemExit(
            "pick_place requires --acknowledge-soft-block-pick-place"
        )
    if not 100 <= args.command_interval_ms <= args.segment_duration_ms:
        raise SystemExit("command interval must be in [100, segment duration]")
    if args.execution_waypoints < 8:
        raise SystemExit("execution-waypoints must be at least 8")
    if CONSERVATIVE_PULSE_LIMITS[3] != (0, 1000):
        raise SystemExit("J3 hardware envelope is not configured as [0, 1000]")
    lower_j1, upper_j1 = CONSERVATIVE_PULSE_LIMITS[1]
    if not lower_j1 <= args.roadside_j1_pulse <= upper_j1:
        raise SystemExit("roadside J1 pulse is outside the hardware envelope")


def main() -> int:
    args = build_parser().parse_args()
    validate_args(args)
    run_dir = args.output_dir / datetime.now().strftime("run_%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    write_json(run_dir / "run_config.json", vars(args))

    calibration = ArmJointCalibration.from_file()
    executor = SmoothHardwareExecutor(args, calibration)
    if args.resume_grasp_run is not None:
        source = args.resume_grasp_run
        if source.is_dir():
            source = source / "trial_001" / "projected_trajectory.json"
        payload = json.loads(source.read_text(encoding="utf-8"))
        resume_dir = args.output_dir / datetime.now().strftime(
            "resume_%Y%m%d_%H%M%S"
        )
        resume_dir.mkdir(parents=True, exist_ok=True)
        write_json(resume_dir / "run_config.json", vars(args))
        try:
            report = executor.resume_pick_place_from_grasp(
                payload["pulse_trajectory"]
            )
            write_json(resume_dir / "hardware_cycle.json", report)
            print(json.dumps(report, ensure_ascii=False), flush=True)
            return 0
        finally:
            if not args.no_feedback_bridge:
                start_feedback_bridge(args, resume_dir)

    rclpy.init()
    node = ObservationNode(args.point_topic)
    previous_block = None
    feedback_process = None
    trial_index = 0
    try:
        node.wait_for_home(tolerance_rad=args.home_tolerance_rad, timeout_s=10.0)
        while args.max_trials == 0 or trial_index < args.max_trials:
            block = node.wait_for_stable_block(
                samples=args.stable_samples,
                max_span_m=args.stable_max_span_m,
                timeout_s=args.observation_timeout_s,
                previous=previous_block,
                move_threshold_m=(
                    0.0 if previous_block is None else args.target_move_threshold_m
                ),
            )
            trial_index += 1
            trial_dir = run_dir / f"trial_{trial_index:03d}"
            trial_dir.mkdir(parents=True, exist_ok=True)
            write_json(trial_dir / "stable_block.json", {"block_xyz_m": block})

            planner = None
            try:
                status, planner = plan_once(args, trial_dir)
                write_json(trial_dir / "planner_status.json", status)
                projected = project_joint_trajectory_to_pulse_limits(
                    status,
                    calibration,
                    gripper_state="fully_open",
                )
                write_json(trial_dir / "projected_trajectory.json", projected)
                endpoint_joints = dict(
                    zip(JOINT_NAMES, projected["joint_positions_rad"][-1])
                )
                endpoint = tcp_point(endpoint_joints)
                requested = status["target_xyz_m"]
                geometry = {
                    "stable_block_xyz_m": block,
                    "requested_target_xyz_m": requested,
                    "achieved_fk_tip_xyz_m": [endpoint.x, endpoint.y, endpoint.z],
                    "achieved_minus_requested_m": [
                        endpoint.x - requested[0],
                        endpoint.y - requested[1],
                        endpoint.z - requested[2],
                    ],
                    "exact_target_reached": projected["exact_target_reached"],
                    "projected_to_hardware_boundary": projected[
                        "projected_to_hardware_boundary"
                    ],
                }
                write_json(trial_dir / "endpoint_geometry.json", geometry)
            finally:
                terminate_process(planner)

            hardware_report = executor.execute_cycle(projected["pulse_trajectory"])
            write_json(trial_dir / "hardware_cycle.json", hardware_report)
            previous_block = block
            if not args.no_feedback_bridge:
                feedback_process = start_feedback_bridge(args, trial_dir)
            node.wait_for_home(tolerance_rad=args.home_tolerance_rad, timeout_s=10.0)
            summary = {
                "trial": trial_index,
                "block_xyz_m": block,
                "planner_target_xyz_m": status["target_xyz_m"],
                "exact_target_reached": projected["exact_target_reached"],
                "projected_to_hardware_boundary": projected[
                    "projected_to_hardware_boundary"
                ],
                "final_approach_pulses": projected["pulse_trajectory"][-1],
                "hardware_status": hardware_report["status"],
                "returned_home": True,
            }
            write_json(trial_dir / "summary.json", summary)
            print(json.dumps(summary, ensure_ascii=False), flush=True)
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        write_json(run_dir / "fatal_error.json", {"error": str(exc), "trial": trial_index})
        raise
    finally:
        if (
            not args.no_feedback_bridge
            and (feedback_process is None or feedback_process.poll() is not None)
        ):
            try:
                start_feedback_bridge(args, run_dir)
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
