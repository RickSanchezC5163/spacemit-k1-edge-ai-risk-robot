#!/usr/bin/env python3
"""Fail-closed readiness audit for the one-click five-minute demo."""

from __future__ import annotations

import argparse
import json
import os
from datetime import datetime
from pathlib import Path
from typing import Any


def read_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def audit(repo_dir: Path, arm_mode: str = "hardware") -> dict[str, Any]:
    errors: list[str] = []
    warnings: list[str] = []
    checks: dict[str, Any] = {}

    handoff_command = os.environ.get("K1_BOOT_MISSION_ARM_HANDOFF_COMMAND", "").strip()
    checks["arm_handoff_command"] = bool(handoff_command)
    if not handoff_command:
        errors.append("missing K1_BOOT_MISSION_ARM_HANDOFF_COMMAND")

    for name, path in (
        ("qwen_model", Path("/home/soc/local-llm/models/qwen2.5-0.5b-instruct-q4_k_m.gguf")),
        ("llama_cli", Path("/home/soc/local-llm/pkg/llama-tools-spacemit/usr/bin/llama-cli")),
        ("chromium", Path("/usr/bin/chromium-browser")),
    ):
        checks[name] = str(path) if path.exists() else None
        if not path.exists():
            errors.append(f"missing {name}: {path}")

    if arm_mode == "simulated":
        simulator = repo_dir / "tools" / "run_k1_simulated_arm_handoff.py"
        checks["arm_simulator"] = str(simulator) if simulator.is_file() else None
        if not simulator.is_file():
            errors.append(f"missing arm simulator: {simulator}")
        warnings.append("arm clearance is a timed simulation; no arm or gripper hardware will execute")
    else:
        arm_port = Path(os.environ.get("K1_ARM_PORT", "/dev/ttyUSB1"))
        required_paths = (
            ("arm_serial", arm_port),
            ("workspace_setup", repo_dir / "install" / "setup.bash"),
            ("arm_calibration", repo_dir / "configs" / "arm_joint_calibration_v1.json"),
            ("d435_arm_geometry", repo_dir / "configs" / "arm_d435_visual_servo_config.json"),
            ("arm_target_adapter", repo_dir / "tools" / "publish_k1_arm_target_from_risk_state.py"),
            ("arm_handoff_runner", repo_dir / "tools" / "run_k1_real_arm_handoff.py"),
            ("arm_cycle_runner", repo_dir / "tools" / "run_automatic_arm_yz2_multi_position.py"),
            (
                "risk_model",
                repo_dir
                / "models"
                / "risk_vision"
                / "yolov8n_480x640_q_truncated6_balanced_blockage03.onnx",
            ),
        )
        for name, path in required_paths:
            checks[name] = str(path) if path.exists() else None
            if not path.exists():
                errors.append(f"missing {name}: {path}")

        config_path = repo_dir / "configs" / "arm_d435_visual_servo_config.json"
        try:
            config = read_json(config_path)
        except Exception as exc:
            errors.append(f"invalid D435 arm geometry config: {exc}")
            config = {}
        geometry = config.get("arm_relative_geometry") or {}
        offset = (config.get("rviz") or {}).get("coordinate_calibration_offset_m")
        if geometry.get("status") != "measured_approximate":
            errors.append("D435-to-arm measured geometry is missing")
        if not isinstance(offset, list) or len(offset) != 3:
            errors.append("RViz/MoveIt blockage coordinate offset is invalid")
        checks["perception_resource_policy"] = {
            "reuse_integrated_d435_yolo": True,
            "second_camera_pipeline": False,
            "target_source": "alarm_state.json current blockage detection",
        }
        warnings.append(
            "hardware mode uses the field-calibrated automatic pick/place path; "
            "D435 stream health is checked after the integrated detector starts"
        )

    return {
        "schema_version": "k1_final_demo_readiness_v2",
        "checked_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "ready": not errors,
        "deadline_s": 300,
        "arm_mode": arm_mode,
        "checks": checks,
        "warnings": warnings,
        "errors": errors,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-dir", type=Path, default=Path.cwd())
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--arm-mode",
        choices=("hardware", "simulated"),
        default=os.environ.get("K1_BOOT_MISSION_ARM_MODE", "hardware"),
    )
    args = parser.parse_args()
    result = audit(args.repo_dir.resolve(), arm_mode=args.arm_mode)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(
            json.dumps(result, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result["ready"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
