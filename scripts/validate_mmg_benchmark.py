#!/usr/bin/env python3
"""Validate completion gates for a full MMG turning-circle and zig-zag campaign."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


def validate_benchmark_summary(
    summary: dict[str, Any], *, min_switch_events: int = 2
) -> list[str]:
    """Return validation errors for missing 90/180-degree turns or zig-zag reversals."""
    if min_switch_events < 1:
        raise ValueError("min_switch_events must be at least one.")

    errors: list[str] = []
    turning = summary.get("turning")
    if not isinstance(turning, dict):
        errors.append("benchmark summary is missing the turning section.")
    else:
        for backend in ("pymaneuvering", "shipmmg"):
            metrics = turning.get(backend)
            if not isinstance(metrics, dict):
                errors.append(f"{backend}: turning metrics are missing.")
                continue
            for key, description in (
                ("advance_90_m", "90-degree Advance"),
                ("transfer_90_m", "90-degree Transfer"),
                ("tactical_diameter_180_m", "180-degree Tactical Diameter"),
                ("time_to_90_deg_s", "90-degree turn time"),
                ("time_to_180_deg_s", "180-degree turn time"),
            ):
                value = metrics.get(key)
                if not isinstance(value, (int, float)) or isinstance(value, bool):
                    errors.append(f"{backend}: {description} was not reached or is missing.")
                elif not __import__("math").isfinite(float(value)):
                    errors.append(f"{backend}: {description} is non-finite.")

    zigzag = summary.get("zigzag")
    if not isinstance(zigzag, dict):
        errors.append("benchmark summary is missing the zigzag section.")
    else:
        for key in ("pymaneuvering_switch_events", "shipmmg_switch_events"):
            events = zigzag.get(key)
            if not isinstance(events, list) or len(events) < min_switch_events:
                count = len(events) if isinstance(events, list) else 0
                errors.append(
                    f"{key}: observed {count} rudder reversals; "
                    f"at least {min_switch_events} are required."
                )

    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summary", type=Path, required=True, help="benchmark_summary.json from run_mmg_comparison.py.")
    parser.add_argument("--min-switch-events", type=int, default=2)
    args = parser.parse_args()

    if not args.summary.is_file():
        parser.error(f"Benchmark summary does not exist: {args.summary}")
    try:
        summary = json.loads(args.summary.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        parser.error(f"Cannot read benchmark summary: {exc}")
    if not isinstance(summary, dict):
        parser.error("Benchmark summary must contain a JSON object.")

    errors = validate_benchmark_summary(
        summary, min_switch_events=args.min_switch_events
    )
    if errors:
        for error in errors:
            print(f"FAIL: {error}")
        return 1
    print(
        "PASS: both backends reached 90/180-degree turning metrics and "
        f"at least {args.min_switch_events} independent zig-zag rudder reversals."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
