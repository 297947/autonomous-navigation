"""Validate normalized SI time histories from target-vessel maneuvering trials.

A valid dataset passes structural, numeric, provenance and maneuver-input checks only.
It is not evidence that an MMG model has been calibrated or physically validated.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from typing import Any

REQUIRED_COLUMNS = (
    "time_s",
    "x_east_m",
    "y_north_m",
    "heading_enu_rad",
    "surge_mps",
    "sway_mps",
    "yaw_rate_radps",
    "rudder_angle_rad",
    "propeller_rps",
)
CHANNEL_UNITS = {
    "time_s": "s",
    "x_east_m": "m",
    "y_north_m": "m",
    "heading_enu_rad": "rad",
    "surge_mps": "m/s",
    "sway_mps": "m/s",
    "yaw_rate_radps": "rad/s",
    "rudder_angle_rad": "rad",
    "propeller_rps": "rev/s",
}
CHANNEL_METHODS = {"measured", "derived", "estimated"}
MANEUVERS = {"straight", "turning_circle", "zigzag"}
SOURCE_TYPES = {"model_test", "sea_trial"}


def _nonempty(value: Any) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _finite_nonnegative(value: Any) -> bool:
    if isinstance(value, bool):
        return False
    try:
        number = float(value)
    except (TypeError, ValueError):
        return False
    return math.isfinite(number) and number >= 0.0


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def validate_trial_dataset(csv_path: Path, manifest_path: Path) -> dict[str, Any]:
    """Validate one canonical maneuvering dataset and its source/channel manifest."""
    errors: list[str] = []
    warnings: list[str] = []

    if not csv_path.is_file():
        return {
            "status": "blocked",
            "dataset_valid": False,
            "errors": [f"CSV file does not exist: {csv_path}"],
            "warnings": [],
            "scope_note": "Dataset validation only; not MMG calibration or physical validation.",
        }
    if not manifest_path.is_file():
        return {
            "status": "blocked",
            "dataset_valid": False,
            "errors": [f"manifest file does not exist: {manifest_path}"],
            "warnings": [],
            "scope_note": "Dataset validation only; not MMG calibration or physical validation.",
        }

    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return {
            "status": "blocked",
            "dataset_valid": False,
            "errors": [f"cannot read manifest JSON: {exc}"],
            "warnings": [],
            "scope_note": "Dataset validation only; not MMG calibration or physical validation.",
        }
    if not isinstance(manifest, dict):
        manifest = {}
        errors.append("manifest root must be a JSON object")

    for key in (
        "dataset_id",
        "vessel_id",
        "loading_condition",
        "test_condition",
        "raw_source_reference",
    ):
        if not _nonempty(manifest.get(key)):
            errors.append(f"manifest.{key} must be supplied")

    if manifest.get("source_type") not in SOURCE_TYPES:
        errors.append(f"manifest.source_type must be one of {sorted(SOURCE_TYPES)}")
    if manifest.get("maneuver") not in MANEUVERS:
        errors.append(f"manifest.maneuver must be one of {sorted(MANEUVERS)}")
    if manifest.get("coordinate_convention") != "enu":
        errors.append("manifest.coordinate_convention must be 'enu' for the canonical CSV")

    scale_basis = manifest.get("scale_basis")
    scale = manifest.get("scale_to_full")
    if scale_basis not in {"full_scale", "model_scale"}:
        errors.append("manifest.scale_basis must be 'full_scale' or 'model_scale'")
    if not _finite_nonnegative(scale) or float(scale) <= 0.0 or float(scale) > 1.0:
        errors.append("manifest.scale_to_full must be a finite ratio in (0, 1]")
    elif scale_basis == "full_scale" and abs(float(scale) - 1.0) > 1e-9:
        errors.append("full_scale data must use scale_to_full=1.0")
    elif scale_basis == "model_scale" and abs(float(scale) - 1.0) <= 1e-9:
        errors.append("model_scale data must use a scale_to_full ratio below 1.0")

    expected_hash = manifest.get("normalized_csv_sha256")
    actual_hash = _sha256(csv_path)
    if not _nonempty(expected_hash):
        errors.append("manifest.normalized_csv_sha256 must contain the CSV SHA-256")
    elif expected_hash.lower() != actual_hash:
        errors.append("normalized_csv_sha256 SHA-256 does not match the supplied CSV file")

    channels = manifest.get("channels")
    if not isinstance(channels, dict):
        channels = {}
        errors.append("manifest.channels must describe every required canonical channel")
    for channel, unit in CHANNEL_UNITS.items():
        entry = channels.get(channel)
        if not isinstance(entry, dict):
            errors.append(f"manifest.channels.{channel} is missing")
            continue
        if entry.get("unit") != unit:
            errors.append(f"manifest.channels.{channel}.unit must be '{unit}'")
        if entry.get("method") not in CHANNEL_METHODS:
            errors.append(
                f"manifest.channels.{channel}.method must be one of {sorted(CHANNEL_METHODS)}"
            )
        if not _nonempty(entry.get("source_locator")):
            errors.append(f"manifest.channels.{channel}.source_locator is required")
        uncertainty = entry.get("uncertainty")
        if not (_finite_nonnegative(uncertainty) or _nonempty(uncertainty)):
            errors.append(
                f"manifest.channels.{channel}.uncertainty must be non-negative "
                "or explicitly documented, e.g. 'not_reported'"
            )
        if entry.get("method") in {"derived", "estimated"} and not _nonempty(
            entry.get("processing")
        ):
            errors.append(
                f"manifest.channels.{channel}.processing is required for derived/estimated channels"
            )

    rows: list[dict[str, float]] = []
    headers: list[str] = []
    try:
        with csv_path.open(newline="", encoding="utf-8-sig") as stream:
            reader = csv.DictReader(stream)
            headers = list(reader.fieldnames or [])
            if len(headers) != len(set(headers)):
                errors.append("CSV contains duplicate column names")
            missing = [name for name in REQUIRED_COLUMNS if name not in headers]
            if missing:
                errors.append(f"CSV is missing required columns: {', '.join(missing)}")
            else:
                for row_index, raw in enumerate(reader, start=2):
                    parsed: dict[str, float] = {}
                    for name in REQUIRED_COLUMNS:
                        value = raw.get(name)
                        try:
                            number = float(value) if value is not None else math.nan
                        except (TypeError, ValueError):
                            number = math.nan
                        if not math.isfinite(number):
                            errors.append(
                                f"CSV row {row_index}, column {name} must be finite numeric data"
                            )
                            break
                        parsed[name] = number
                    else:
                        rows.append(parsed)
    except (OSError, csv.Error) as exc:
        errors.append(f"cannot read CSV: {exc}")

    if len(rows) < 3:
        errors.append("CSV must contain at least three complete time-history rows")

    dt_values: list[float] = []
    if len(rows) >= 2:
        times = [row["time_s"] for row in rows]
        dt_values = [second - first for first, second in zip(times, times[1:])]
        if any(dt <= 0.0 for dt in dt_values):
            errors.append("time_s must be strictly increasing with no duplicate timestamps")
        if any(dt > 0.0 for dt in dt_values):
            positive_dt = [dt for dt in dt_values if dt > 0.0]
            median_dt = sorted(positive_dt)[len(positive_dt) // 2]
            if any(dt > 10.0 * median_dt for dt in positive_dt):
                warnings.append(
                    "time history contains a sampling gap greater than 10 times the median interval"
                )

    maneuver = manifest.get("maneuver")
    if rows and maneuver == "turning_circle":
        if max(abs(row["rudder_angle_rad"]) for row in rows) < 1e-6:
            errors.append("turning_circle dataset has no non-zero rudder excitation")
    if rows and maneuver == "zigzag":
        signs = []
        for row in rows:
            rudder = row["rudder_angle_rad"]
            sign = 1 if rudder > 1e-6 else -1 if rudder < -1e-6 else 0
            if sign and (not signs or sign != signs[-1]):
                signs.append(sign)
        if len(signs) < 3:
            errors.append(
                "zigzag dataset must contain at least two non-zero rudder sign reversals"
            )

    dataset_valid = not errors
    duration = rows[-1]["time_s"] - rows[0]["time_s"] if len(rows) >= 2 else None
    positive_dt = [dt for dt in dt_values if dt > 0.0]
    report = {
        "status": "valid_dataset" if dataset_valid else "blocked",
        "dataset_valid": dataset_valid,
        "dataset_id": manifest.get("dataset_id"),
        "vessel_id": manifest.get("vessel_id"),
        "maneuver": maneuver,
        "source_type": manifest.get("source_type"),
        "sample_count": len(rows),
        "duration_s": duration,
        "median_sample_interval_s": (
            sorted(positive_dt)[len(positive_dt) // 2] if positive_dt else None
        ),
        "csv_sha256": actual_hash,
        "columns": headers,
        "errors": errors,
        "warnings": warnings,
        "scope_note": (
            "A valid dataset has canonical SI channels, increasing timestamps and traceable "
            "channel provenance. This does not identify MMG coefficients, calibrate a model, "
            "or establish physical validity."
        ),
    }
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, required=True, help="Normalized SI maneuvering CSV")
    parser.add_argument("--manifest", type=Path, required=True, help="Dataset provenance JSON")
    parser.add_argument("--json-out", type=Path, help="Optional machine-readable report path")
    args = parser.parse_args()

    report = validate_trial_dataset(args.csv, args.manifest)
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0 if report["dataset_valid"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
