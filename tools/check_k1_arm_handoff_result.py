#!/usr/bin/env python3
"""Validate the fail-closed arm result that unlocks mission continuation."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


def validate_result(result: dict[str, Any], mode: str = "hardware") -> list[str]:
    errors: list[str] = []
    if mode == "simulated":
        if result.get("status") != "succeeded_simulation":
            errors.append(f"arm simulation result is not successful: {result.get('status')}")
        if result.get("simulation") is not True:
            errors.append("arm result is not explicitly marked as a simulation")
        if result.get("hardware_executed") is not False:
            errors.append("arm simulation result must confirm that hardware was not executed")
        try:
            if float(result.get("duration_s", 0)) <= 0:
                errors.append("arm simulation result has no positive duration")
        except (TypeError, ValueError):
            errors.append("arm simulation duration is invalid")
    else:
        if result.get("status") != "succeeded":
            errors.append(f"arm result is not successful: {result.get('status')}")
        if result.get("hardware_executed") is not True:
            errors.append("arm result does not confirm hardware execution")
        if result.get("obstacle_removed") is not True:
            errors.append("arm result does not confirm obstacle removal")
        if result.get("returned_home") is not True:
            errors.append("arm result does not confirm Home return")
        if result.get("base_zero_maintained") is not True:
            errors.append("arm result does not confirm continuous base zero")
        post = result.get("post_verification") or {}
        if post.get("accepted") is not True:
            errors.append("arm result has no accepted post-removal verification")
    if result.get("automatic_home_attempted") is not False:
        errors.append("arm result does not confirm the reviewed recovery policy")
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("hardware", "simulated"), default="hardware")
    parser.add_argument("result_json", type=Path)
    args = parser.parse_args()
    try:
        result = json.loads(args.result_json.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        print(f"invalid arm result: {exc}")
        return 2
    errors = validate_result(result, mode=args.mode)
    if errors:
        print("; ".join(errors))
        return 1
    print(f"arm handoff result accepted ({args.mode})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
