#!/usr/bin/env python3
"""Execute one guarded real-arm pick/place at the 57-step handoff.

The mission keeps its existing D435/SpaceMIT detector alive. This process adds
only a JSON-to-ROS point adapter, a low-rate arm feedback bridge, and headless
MoveIt. It owns the arm serial port exclusively and fails closed if the base
moves, odometry becomes stale, the controller re-enumerates, or verification
does not prove that the blockage left its original position.
"""

from __future__ import annotations

import argparse
import fcntl
import json
import math
import os
import signal
import subprocess
import sys
import time
import urllib.request
from datetime import datetime
from pathlib import Path
from typing import Any, Mapping, Sequence


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.publish_k1_arm_target_from_risk_state import select_blockage_target


def now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def atomic_write_json(path: Path, payload: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, default=str) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, path)


def terminate_group(
    process: subprocess.Popen[Any] | None, timeout_s: float = 3.0
) -> None:
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=timeout_s)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            pass


def load_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def base_zero_snapshot(url: str) -> dict[str, Any]:
    with urllib.request.urlopen(url, timeout=1.0) as response:
        state = json.load(response)
    motion = state.get("motion") or {}
    odom = state.get("odom") or {}
    linear_x = float(odom.get("linear_x", math.inf))
    angular_z = float(odom.get("angular_z", math.inf))
    age_s = float(odom.get("age_s", math.inf))
    zero = bool(
        motion.get("state") == "idle"
        and age_s <= 0.8
        and abs(linear_x) <= 0.01
        and abs(angular_z) <= 0.03
    )
    return {
        "zero": zero,
        "motion_state": motion.get("state"),
        "odom_age_s": age_s,
        "linear_x": linear_x,
        "angular_z": angular_z,
    }


def wait_for_base_zero(url: str, timeout_s: float) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    consecutive = 0
    latest: dict[str, Any] = {}
    while time.monotonic() < deadline:
        try:
            latest = base_zero_snapshot(url)
        except Exception as exc:
            latest = {"zero": False, "error": str(exc)}
        consecutive = consecutive + 1 if latest.get("zero") else 0
        if consecutive >= 5:
            return latest
        time.sleep(0.1)
    raise RuntimeError(f"base did not settle before arm handoff: {latest}")


def command_with_cpuset(command: Sequence[str], cpuset: str) -> list[str]:
    return (["taskset", "-c", cpuset] if cpuset else []) + list(command)


def spawn(
    command: Sequence[str],
    log_path: Path,
    env: Mapping[str, str],
    cpuset: str = "",
) -> subprocess.Popen[Any]:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    stream = log_path.open("ab")
    return subprocess.Popen(
        command_with_cpuset(command, cpuset),
        cwd=ROOT,
        env=dict(env),
        stdin=subprocess.DEVNULL,
        stdout=stream,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )


def ros_service_available(name: str) -> bool:
    completed = subprocess.run(
        ["ros2", "service", "list"],
        cwd=ROOT,
        check=False,
        capture_output=True,
        text=True,
        timeout=5,
    )
    return completed.returncode == 0 and name in completed.stdout.splitlines()


def wait_for_service(name: str, timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if ros_service_available(name):
            return
        time.sleep(0.5)
    raise RuntimeError(f"ROS service did not become ready: {name}")


def wait_for_target_health(path: Path, timeout_s: float) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    latest: dict[str, Any] = {}
    while time.monotonic() < deadline:
        try:
            latest = load_json(path)
            if latest.get("state") == "tracked" and latest.get("target"):
                return latest
        except (OSError, json.JSONDecodeError):
            pass
        time.sleep(0.2)
    raise RuntimeError(f"no stable blockage target from integrated YOLO: {latest}")


def newest_trial(
    output_dir: Path, started_wall: float
) -> tuple[Path, dict[str, Any], dict[str, Any]]:
    runs = sorted(
        (
            path
            for path in output_dir.glob("run_*")
            if path.is_dir() and path.stat().st_mtime >= started_wall - 1.0
        ),
        key=lambda path: path.stat().st_mtime,
        reverse=True,
    )
    if not runs:
        raise RuntimeError("arm runner produced no run directory")
    trial = runs[0] / "trial_001"
    return (
        trial,
        load_json(trial / "summary.json"),
        load_json(trial / "hardware_cycle.json"),
    )


def verify_blockage_moved(
    risk_state: Path,
    config: Mapping[str, Any],
    original_xyz: Sequence[float],
    min_confidence: float,
    timeout_s: float,
    not_before_mtime: float,
    movement_threshold_m: float,
) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    last_mtime = not_before_mtime
    missing_updates = 0
    latest: dict[str, Any] | None = None
    while time.monotonic() < deadline:
        try:
            mtime = risk_state.stat().st_mtime
            if mtime <= last_mtime:
                time.sleep(0.15)
                continue
            last_mtime = mtime
            state = load_json(risk_state)
            latest = select_blockage_target(state, config, min_confidence)
            if latest is None:
                missing_updates += 1
                if missing_updates >= 2:
                    return {
                        "accepted": True,
                        "basis": "blockage_absent_in_two_fresh_inference_updates",
                        "fresh_updates": missing_updates,
                    }
            else:
                missing_updates = 0
                current = latest["center_xyz_m"]
                displacement = math.dist(
                    tuple(float(value) for value in original_xyz),
                    tuple(float(value) for value in current),
                )
                if displacement >= movement_threshold_m:
                    return {
                        "accepted": True,
                        "basis": "blockage_moved_from_original_position",
                        "displacement_m": round(displacement, 4),
                        "current_target": latest,
                    }
        except (OSError, json.JSONDecodeError, TypeError, ValueError):
            pass
        time.sleep(0.15)
    return {
        "accepted": False,
        "basis": "post_verification_timeout",
        "last_target": latest,
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--request", type=Path, default=os.environ.get("K1_ARM_HANDOFF_REQUEST")
    )
    parser.add_argument(
        "--result", type=Path, default=os.environ.get("K1_ARM_HANDOFF_RESULT")
    )
    parser.add_argument(
        "--run-dir", type=Path, default=os.environ.get("K1_ARM_HANDOFF_RUN_DIR")
    )
    parser.add_argument(
        "--risk-state", type=Path, default=os.environ.get("K1_ARM_RISK_STATE")
    )
    parser.add_argument(
        "--arm-port", default=os.environ.get("K1_ARM_PORT", "/dev/ttyUSB1")
    )
    parser.add_argument("--point-topic", default="/detected_block/point")
    parser.add_argument(
        "--controller-state-url", default="http://127.0.0.1:8769/api/state"
    )
    parser.add_argument(
        "--timeout-s",
        type=float,
        default=float(os.environ.get("K1_ARM_EXECUTION_TIMEOUT_S", "75")),
    )
    parser.add_argument("--post-verify-timeout-s", type=float, default=6.0)
    parser.add_argument("--movement-threshold-m", type=float, default=0.05)
    parser.add_argument("--min-confidence", type=float, default=0.15)
    parser.add_argument("--cpuset", default=os.environ.get("K1_ARM_CPUSET", ""))
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if not all((args.request, args.result, args.run_dir, args.risk_state)):
        raise SystemExit("request, result, run-dir, and risk-state are required")
    args.run_dir.mkdir(parents=True, exist_ok=True)
    progress_path = Path(
        os.environ.get("K1_ARM_HANDOFF_PROGRESS", args.run_dir / "progress.json")
    )

    def progress(phase: str, detail: str, **extra: Any) -> None:
        atomic_write_json(
            progress_path,
            {
                "schema_version": "k1_real_arm_handoff_progress_v1",
                "phase": phase,
                "detail": detail,
                "updated_at": now_iso(),
                **extra,
            },
        )

    request = load_json(args.request)
    if (
        request.get("arm_mode") != "hardware"
        or request.get("base_must_remain_zero") is not True
    ):
        raise SystemExit("invalid hardware handoff request")
    progress("accepted", "hardware handoff process accepted the step-27 request")

    started_at = now_iso()
    started_mono = time.monotonic()
    result: dict[str, Any] = {
        "schema_version": "k1_arm_handoff_result_v2",
        "status": "failed",
        "hardware_executed": False,
        "automatic_home_attempted": False,
        "obstacle_removed": False,
        "returned_home": False,
        "base_zero_maintained": False,
        "post_verification": {"accepted": False, "basis": "not_run"},
        "started_at": started_at,
    }
    lock_stream = Path("/tmp/k1_real_arm_handoff.lock").open("w")
    processes: list[subprocess.Popen[Any]] = []
    moveit_started = False
    env = os.environ.copy()
    env.setdefault("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")
    env.update(
        {
            "PYTHONUNBUFFERED": "1",
            "OMP_NUM_THREADS": "1",
            "OPENBLAS_NUM_THREADS": "1",
            "MKL_NUM_THREADS": "1",
            "NUMEXPR_NUM_THREADS": "1",
        }
    )
    try:
        fcntl.flock(lock_stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        arm_device = Path(args.arm_port)
        if not arm_device.exists():
            raise RuntimeError(f"arm controller is missing: {arm_device}")
        device_identity = (arm_device.stat().st_rdev, arm_device.resolve())
        time.sleep(0.5)
        if (
            not arm_device.exists()
            or (arm_device.stat().st_rdev, arm_device.resolve()) != device_identity
        ):
            raise RuntimeError("arm controller changed during the stability window")
        initial_base = wait_for_base_zero(args.controller_state_url, 5.0)
        progress(
            "preflight_ok", "arm device identity is stable and the base is stopped"
        )

        health_path = args.run_dir / "arm_target_health.json"
        target_process = spawn(
            [
                sys.executable,
                "tools/publish_k1_arm_target_from_risk_state.py",
                "--risk-state",
                str(args.risk_state),
                "--point-topic",
                args.point_topic,
                "--health-json",
                str(health_path),
                "--min-confidence",
                str(args.min_confidence),
            ],
            args.run_dir / "arm_target_adapter.log",
            env,
            args.cpuset,
        )
        processes.append(target_process)
        target_health = wait_for_target_health(health_path, 10.0)
        progress("target_ready", "integrated YOLO blockage target is ready")

        feedback_process = spawn(
            [
                sys.executable,
                "tools/run_arm_bus_servo_state_bridge.py",
                "--port",
                args.arm_port,
                "--rate",
                "2",
                "--timeout",
                "0.5",
                "--joint-state-topic",
                "/joint_states",
            ],
            args.run_dir / "arm_feedback_bridge.log",
            env,
            args.cpuset,
        )
        processes.append(feedback_process)
        topic_check = subprocess.run(
            ["timeout", "8", "ros2", "topic", "echo", "/joint_states", "--once"],
            cwd=ROOT,
            env=env,
            check=False,
            capture_output=True,
            text=True,
        )
        if topic_check.returncode != 0:
            raise RuntimeError("real arm feedback did not reach /joint_states")
        progress("feedback_ready", "real joint feedback reached ROS")

        if not ros_service_available("/plan_kinematic_path"):
            moveit_process = spawn(
                [
                    "ros2",
                    "launch",
                    "mechanical_arm_1_moveit_config",
                    "demo.launch.py",
                    "attach_to_chassis:=false",
                    "use_joint_state_gui:=false",
                    "use_rviz:=false",
                ],
                args.run_dir / "moveit_headless.log",
                env,
                args.cpuset,
            )
            processes.append(moveit_process)
            moveit_started = True
        wait_for_service("/plan_kinematic_path", 20.0)
        progress("moveit_ready", "headless MoveIt planning service is ready")

        output_dir = args.run_dir / "automatic_pick_place"
        output_dir.mkdir(parents=True, exist_ok=True)
        runner_started_wall = time.time()
        runner = spawn(
            [
                sys.executable,
                "tools/run_automatic_arm_yz2_multi_position.py",
                "--enable-hardware",
                "--acknowledge-j3-physical-range",
                "--task-mode",
                "pick_place",
                "--acknowledge-soft-block-pick-place",
                "--max-trials",
                "1",
                "--point-topic",
                args.point_topic,
                "--output-dir",
                str(output_dir),
                "--execution-waypoints",
                os.environ.get("K1_ARM_EXECUTION_WAYPOINTS", "48"),
                "--segment-duration-ms",
                os.environ.get("K1_ARM_SEGMENT_DURATION_MS", "500"),
                "--command-interval-ms",
                os.environ.get("K1_ARM_COMMAND_INTERVAL_MS", "250"),
                "--max-command-rate-pulse-per-s",
                os.environ.get("K1_ARM_MAX_COMMAND_RATE", "120"),
                "--roadside-j1-pulse",
                os.environ.get("K1_ARM_ROADSIDE_J1_PULSE", "650"),
                "--lift-waypoints",
                os.environ.get("K1_ARM_LIFT_WAYPOINTS", "8"),
                "--port",
                args.arm_port,
                "--no-feedback-bridge",
            ],
            args.run_dir / "automatic_pick_place.log",
            env,
            args.cpuset,
        )
        processes.append(runner)
        progress("executing", "guarded pick-place path is executing")
        deadline = time.monotonic() + args.timeout_s
        violation_started = None
        last_base: dict[str, Any] = initial_base
        while runner.poll() is None:
            if time.monotonic() >= deadline:
                terminate_group(runner)
                raise TimeoutError(f"arm execution exceeded {args.timeout_s:.1f}s")
            try:
                last_base = base_zero_snapshot(args.controller_state_url)
            except Exception as exc:
                last_base = {"zero": False, "error": str(exc)}
            if last_base.get("zero"):
                violation_started = None
            elif violation_started is None:
                violation_started = time.monotonic()
            elif time.monotonic() - violation_started >= 0.4:
                terminate_group(runner)
                raise RuntimeError(
                    f"base-zero contract violated during arm motion: {last_base}"
                )
            if (
                not arm_device.exists()
                or (arm_device.stat().st_rdev, arm_device.resolve()) != device_identity
            ):
                terminate_group(runner)
                raise RuntimeError(
                    "arm controller disconnected or re-enumerated during execution"
                )
            time.sleep(0.1)
        if runner.returncode != 0:
            raise RuntimeError(
                f"automatic arm runner failed with rc={runner.returncode}"
            )

        trial_dir, summary, hardware = newest_trial(output_dir, runner_started_wall)
        if hardware.get("status") != "pick_place_verified_returned_home":
            raise RuntimeError(
                f"arm cycle did not return Home: {hardware.get('status')}"
            )
        if summary.get("returned_home") is not True:
            raise RuntimeError("arm summary does not confirm Home return")
        progress(
            "post_verifying", "path returned Home; verifying blockage displacement"
        )
        post = verify_blockage_moved(
            args.risk_state,
            load_json(ROOT / "configs" / "arm_d435_visual_servo_config.json"),
            summary["block_xyz_m"],
            args.min_confidence,
            args.post_verify_timeout_s,
            runner_started_wall,
            args.movement_threshold_m,
        )
        if post.get("accepted") is not True:
            raise RuntimeError(f"post-removal verification failed: {post}")
        final_base = wait_for_base_zero(args.controller_state_url, 3.0)
        result.update(
            {
                "status": "succeeded",
                "hardware_executed": True,
                "obstacle_removed": True,
                "returned_home": True,
                "base_zero_maintained": True,
                "post_verification": post,
                "serial_port": args.arm_port,
                "trial_dir": str(trial_dir),
                "hardware_status": hardware["status"],
                "initial_target": target_health.get("target"),
                "initial_base_zero": initial_base,
                "final_base_zero": final_base,
                "resource_policy": {
                    "reuse_integrated_d435_yolo": True,
                    "second_camera_pipeline_started": False,
                    "arm_serial_exclusive_lock": True,
                    "feedback_poll_hz": 2,
                    "moveit_headless": True,
                    "moveit_started_by_handoff": moveit_started,
                    "thread_limits": 1,
                    "cpuset": args.cpuset or None,
                },
            }
        )
        progress("succeeded", "arm clearance and post-verification succeeded")
        return_code = 0
    except Exception as exc:
        result["error"] = str(exc)
        result["failure_policy"] = "stop_mission_no_automatic_recovery"
        progress("failed", str(exc))
        return_code = 1
    finally:
        for process in reversed(processes):
            terminate_group(process)
        result["completed_at"] = now_iso()
        result["duration_s"] = round(time.monotonic() - started_mono, 3)
        atomic_write_json(args.result, result)
        fcntl.flock(lock_stream, fcntl.LOCK_UN)
        lock_stream.close()
        print(json.dumps(result, ensure_ascii=False), flush=True)
    return return_code


if __name__ == "__main__":
    raise SystemExit(main())
