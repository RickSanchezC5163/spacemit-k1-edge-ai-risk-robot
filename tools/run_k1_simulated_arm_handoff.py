#!/usr/bin/env python3
"""Produce an explicit timed simulation result for the mission arm handoff."""

from __future__ import annotations

import json
import os
import time
from datetime import datetime
from pathlib import Path


def now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def main() -> int:
    request_path = Path(os.environ["K1_ARM_HANDOFF_REQUEST"])
    result_path = Path(os.environ["K1_ARM_HANDOFF_RESULT"])
    progress_path = Path(
        os.environ.get(
            "K1_ARM_HANDOFF_PROGRESS",
            result_path.with_name("simulation_progress.json"),
        )
    )
    duration_s = float(os.environ.get("K1_SIMULATED_ARM_DURATION_S", "30"))
    if not 0.1 <= duration_s <= 120.0:
        raise ValueError("K1_SIMULATED_ARM_DURATION_S must be within 0.1..120 seconds")
    request = json.loads(request_path.read_text(encoding="utf-8"))
    if request.get("base_must_remain_zero") is not True:
        raise RuntimeError("arm simulation requires the base-zero handoff contract")

    result_path.parent.mkdir(parents=True, exist_ok=True)
    started_at = now_iso()
    started = time.monotonic()
    while True:
        elapsed_s = time.monotonic() - started
        if elapsed_s >= duration_s:
            break
        progress = {
            "schema_version": "k1_simulated_arm_progress_v1",
            "phase": "simulating_arm_clearance",
            "started_at": started_at,
            "elapsed_s": round(elapsed_s, 1),
            "duration_s": duration_s,
            "progress_percent": round(min(100.0, elapsed_s / duration_s * 100.0), 1),
        }
        progress_path.parent.mkdir(parents=True, exist_ok=True)
        temporary = progress_path.with_suffix(progress_path.suffix + ".tmp")
        temporary.write_text(
            json.dumps(progress, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        os.replace(temporary, progress_path)
        time.sleep(min(0.5, max(0.0, duration_s - elapsed_s)))

    result = {
        "schema_version": "k1_arm_handoff_result_v1",
        "status": "succeeded_simulation",
        "simulation": True,
        "hardware_executed": False,
        "automatic_home_attempted": False,
        "obstacle_removed": False,
        "started_at": started_at,
        "completed_at": now_iso(),
        "duration_s": round(time.monotonic() - started, 3),
        "evidence_boundary": "timed orchestration simulation; no arm or gripper command was sent",
    }
    temporary = result_path.with_suffix(".tmp")
    temporary.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, result_path)
    print(json.dumps(result, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
