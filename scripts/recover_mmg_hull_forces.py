"""Recover nondimensional hull-force samples from trial and appendage-force CSV data."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import numpy as np

from shipnav.ship_model.mmg_inverse_dynamics import (
    AppendageForceSamples,
    MMGMassProperties,
    recover_hull_force_samples,
)

REQUIRED_COLUMNS = (
    "time_s",
    "surge_mps",
    "sway_mps",
    "yaw_rate_radps",
    "x_prop_n",
    "y_prop_n",
    "n_prop_nm",
    "x_rudder_n",
    "y_rudder_n",
    "n_rudder_nm",
)


def read_trial_and_appendage_csv(path: Path) -> dict[str, np.ndarray]:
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

    columns = {name: [] for name in REQUIRED_COLUMNS}
    for row_index, row in enumerate(rows, start=2):
        for name in REQUIRED_COLUMNS:
            try:
                columns[name].append(float(row[name]))
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"row {row_index}, column {name} is not numeric"
                ) from exc
    return {name: np.asarray(values, dtype=float) for name, values in columns.items()}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, required=True)
    parser.add_argument("--force-csv-out", type=Path, required=True)
    parser.add_argument("--json-out", type=Path)
    parser.add_argument("--lpp-m", type=float, required=True)
    parser.add_argument("--draft-m", type=float, required=True)
    parser.add_argument("--rho-kg-m3", type=float, required=True)
    parser.add_argument("--mass-kg", type=float, required=True)
    parser.add_argument("--added-mass-x-kg", type=float, required=True)
    parser.add_argument("--added-mass-y-kg", type=float, required=True)
    parser.add_argument("--inertia-zg-kgm2", type=float, required=True)
    parser.add_argument("--added-inertia-z-kgm2", type=float, required=True)
    parser.add_argument("--xg-m", type=float, required=True)
    parser.add_argument(
        "--sway-reference",
        choices=("midship", "cg"),
        default="midship",
    )
    args = parser.parse_args()

    try:
        columns = read_trial_and_appendage_csv(args.csv)
        result = recover_hull_force_samples(
            time_s=columns["time_s"],
            surge_mps=columns["surge_mps"],
            sway_mps=columns["sway_mps"],
            yaw_rate_radps=columns["yaw_rate_radps"],
            appendage_forces=AppendageForceSamples(
                x_prop_n=columns["x_prop_n"],
                y_prop_n=columns["y_prop_n"],
                n_prop_nm=columns["n_prop_nm"],
                x_rudder_n=columns["x_rudder_n"],
                y_rudder_n=columns["y_rudder_n"],
                n_rudder_nm=columns["n_rudder_nm"],
            ),
            mass_properties=MMGMassProperties(
                mass_kg=args.mass_kg,
                added_mass_x_kg=args.added_mass_x_kg,
                added_mass_y_kg=args.added_mass_y_kg,
                inertia_zg_kgm2=args.inertia_zg_kgm2,
                added_inertia_z_kgm2=args.added_inertia_z_kgm2,
                x_g_m=args.xg_m,
            ),
            lpp_m=args.lpp_m,
            draft_m=args.draft_m,
            water_density_kg_m3=args.rho_kg_m3,
            sway_reference=args.sway_reference,
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

    args.force_csv_out.parent.mkdir(parents=True, exist_ok=True)
    samples = result.hull_force_samples
    with args.force_csv_out.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            (
                "surge_mps",
                "sway_midship_mps",
                "yaw_rate_radps",
                "x_h_prime",
                "y_h_prime",
                "n_h_prime",
            )
        )
        writer.writerows(
            zip(
                samples.surge_mps,
                samples.sway_midship_mps,
                samples.yaw_rate_radps,
                samples.x_h_prime,
                samples.y_h_prime,
                samples.n_h_prime,
            )
        )

    report: dict[str, Any] = {
        "status": "hull_force_residuals_recovered",
        "input_csv": str(args.csv),
        "output_force_csv": str(args.force_csv_out),
        "diagnostics": result.diagnostics,
        "next_step": (
            "Pass output_force_csv to scripts/identify_mmg_hull_derivatives.py "
            "with the same Lpp and the source-consistent polynomial basis."
        ),
        "limitations": [
            "Appendage forces must be measured or independently modelled.",
            "Mass and added-mass properties must be sourced or explicitly treated as uncertain.",
            "Numerical differentiation requires noise filtering and uncertainty analysis.",
            "Recovered hull-force residuals are not independent validation data.",
        ],
    }
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
