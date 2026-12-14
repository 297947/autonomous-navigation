"""Identify nondimensional 3-DOF MMG hull derivatives from force-separated CSV data."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import numpy as np

from shipnav.ship_model.mmg_hull_identification import (
    HullForceSamples,
    identify_mmg_hull_derivatives,
)

REQUIRED_COLUMNS = (
    "surge_mps",
    "sway_midship_mps",
    "yaw_rate_radps",
    "x_h_prime",
    "y_h_prime",
    "n_h_prime",
)


def read_force_samples(path: Path) -> HullForceSamples:
    with path.open("r", encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None:
            raise ValueError("CSV header row is required")
        missing = sorted(set(REQUIRED_COLUMNS) - set(reader.fieldnames))
        if missing:
            raise ValueError(f"CSV is missing required columns: {missing}")
        rows = list(reader)

    if not rows:
        raise ValueError("CSV contains no data rows")

    columns: dict[str, list[float]] = {name: [] for name in REQUIRED_COLUMNS}
    for row_index, row in enumerate(rows, start=2):
        for name in REQUIRED_COLUMNS:
            try:
                columns[name].append(float(row[name]))
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"row {row_index}, column {name} is not numeric"
                ) from exc

    return HullForceSamples(
        surge_mps=np.asarray(columns["surge_mps"]),
        sway_midship_mps=np.asarray(columns["sway_midship_mps"]),
        yaw_rate_radps=np.asarray(columns["yaw_rate_radps"]),
        x_h_prime=np.asarray(columns["x_h_prime"]),
        y_h_prime=np.asarray(columns["y_h_prime"]),
        n_h_prime=np.asarray(columns["n_h_prime"]),
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, required=True)
    parser.add_argument("--lpp-m", type=float, required=True)
    parser.add_argument("--basis", choices=("vprime", "beta"), default="vprime")
    parser.add_argument("--minimum-samples", type=int, default=30)
    parser.add_argument("--maximum-condition-number", type=float, default=1.0e8)
    parser.add_argument("--json-out", type=Path)
    parser.add_argument(
        "--require-identified",
        action="store_true",
        help="Return exit code 2 unless every equation is full-rank and well-conditioned",
    )
    args = parser.parse_args()

    try:
        samples = read_force_samples(args.csv)
        report: dict[str, Any] = identify_mmg_hull_derivatives(
            samples,
            lpp_m=args.lpp_m,
            basis=args.basis,
            minimum_samples=args.minimum_samples,
            maximum_condition_number=args.maximum_condition_number,
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

    report["source_csv"] = str(args.csv)
    report["force_input_contract"] = {
        "columns": list(REQUIRED_COLUMNS),
        "lateral_velocity_reference": "midship",
        "force_units": "nondimensional_MMG_hull_force_and_moment",
        "required_preprocessing": (
            "Subtract propeller/rudder forces from inverse dynamics and normalize "
            "the remaining hull forces using one documented MMG convention."
        ),
    }
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")

    if args.require_identified and report["status"] != "identified":
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
