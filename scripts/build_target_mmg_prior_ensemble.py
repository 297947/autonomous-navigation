"""Build a reproducible joint scenario ensemble for target MMG sensitivity studies."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import yaml

from shipnav.ship_model.mmg_empirical_prior import (
    DEFAULT_DATASET,
    load_public_mmg_prior_dataset,
)
from shipnav.ship_model.mmg_prior_ensemble import generate_target_mmg_prior_ensemble

DEFAULT_DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)
DEFAULT_JSON_OUT = Path(
    "results/target_cargo_1000t_mmg_prior_ensemble_summary.json"
)
DEFAULT_CSV_OUT = Path(
    "results/target_cargo_1000t_mmg_prior_ensemble_samples.csv"
)


def load_geometry(
    path: Path,
    scenario_id: str | None = None,
) -> dict[str, float]:
    """Load one named geometry scenario without importing another CLI module."""
    basis = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(basis, dict):
        raise ValueError("design basis root must be a mapping")
    selected_id = scenario_id or basis.get("working_geometry_candidate")
    scenario = next(
        (
            item
            for item in basis.get("scenarios", [])
            if item.get("id") == selected_id
        ),
        None,
    )
    if scenario is None:
        raise ValueError(f"design scenario not found: {selected_id}")
    dimensions = scenario.get("reported_dimensions", {})
    assumptions = scenario.get("assumptions", {})
    if "lpp_m" in dimensions:
        lpp_m = float(dimensions["lpp_m"])
    else:
        lpp_m = (
            float(dimensions["length_m"])
            * float(assumptions["lpp_to_reported_length_ratio"])
        )
    target = basis["target_requirements"]
    breadth_m = float(dimensions["breadth_m"])
    draft_m = float(dimensions["draft_m"])
    displacement_mass_kg = float(target["displacement_mass_kg"])
    density = float(target["water_density_kg_m3"]["value"])
    return {
        "lpp_m": lpp_m,
        "breadth_m": breadth_m,
        "draft_m": draft_m,
        "displacement_mass_kg": displacement_mass_kg,
        "water_density_kg_m3": density,
    }


def write_samples_csv(path: Path, samples: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = (
        "sample_id",
        "source_case_id",
        "source_case_weight",
        "Lpp_m",
        "B_m",
        "draft_m",
        "Cb",
        "m_kg",
        "m_x_over_m",
        "m_y_over_m",
        "m_x_kg",
        "m_y_kg",
        "J_z_kgm2",
        "I_zG_kgm2",
        "x_G_over_lpp",
        "x_G_m",
        "kappa_z1_over_lpp",
        "k_zz_over_lpp",
        "D_p_over_d",
        "D_p_m_prior_only",
        "A_R_over_Ld",
        "raw_hull_derivatives_project_enu_beta_basis_json",
        "effective_hull_coefficients_project_enu_json",
        "single_screw_single_rudder_interaction_json",
    )
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        for sample in samples:
            geometry = sample["geometry"]
            mass = sample["mass_properties"]
            auxiliary = sample["auxiliary_geometry_ratios"]
            writer.writerow(
                {
                    "sample_id": sample["sample_id"],
                    "source_case_id": sample["source_case_id"],
                    "source_case_weight": sample["source_case_weight"],
                    "Lpp_m": geometry["Lpp_m"],
                    "B_m": geometry["B_m"],
                    "draft_m": geometry["draft_m"],
                    "Cb": geometry["C_B"],
                    "m_kg": mass["m_kg"],
                    "m_x_over_m": mass["m_x_over_m"],
                    "m_y_over_m": mass["m_y_over_m"],
                    "m_x_kg": mass["m_x_kg"],
                    "m_y_kg": mass["m_y_kg"],
                    "J_z_kgm2": mass["J_z_kgm2"],
                    "I_zG_kgm2": mass["I_zG_kgm2"],
                    "x_G_over_lpp": mass["x_G_over_lpp"],
                    "x_G_m": mass["x_G_m"],
                    "kappa_z1_over_lpp": mass["kappa_z1_over_lpp"],
                    "k_zz_over_lpp": mass["k_zz_over_lpp"],
                    "D_p_over_d": auxiliary["D_p_over_d"],
                    "D_p_m_prior_only": auxiliary["D_p_m_prior_only"],
                    "A_R_over_Ld": auxiliary["A_R_over_Ld"],
                    "raw_hull_derivatives_project_enu_beta_basis_json": json.dumps(
                        sample["raw_hull_derivatives_project_enu_beta_basis"],
                        sort_keys=True,
                    ),
                    "effective_hull_coefficients_project_enu_json": json.dumps(
                        sample["effective_hull_coefficients_project_enu"],
                        sort_keys=True,
                    ),
                    "single_screw_single_rudder_interaction_json": json.dumps(
                        sample["single_screw_single_rudder_interaction"],
                        sort_keys=True,
                    ),
                }
            )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--scenario-id")
    parser.add_argument("--sample-count", type=int, default=1000)
    parser.add_argument("--seed", type=int, default=20261209)
    parser.add_argument("--xg-min", type=float, default=-0.01)
    parser.add_argument("--xg-max", type=float, default=0.035)
    parser.add_argument("--json-out", type=Path, default=DEFAULT_JSON_OUT)
    parser.add_argument("--samples-csv-out", type=Path, default=DEFAULT_CSV_OUT)
    args = parser.parse_args()

    try:
        dataset = load_public_mmg_prior_dataset(args.dataset)
        geometry = load_geometry(args.design_basis, args.scenario_id)
        report = generate_target_mmg_prior_ensemble(
            dataset,
            geometry=geometry,
            sample_count=args.sample_count,
            random_seed=args.seed,
            x_g_over_lpp_range=(args.xg_min, args.xg_max),
        )
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))

    samples = report.pop("samples")
    report["source_design_basis"] = str(args.design_basis)
    report["source_empirical_dataset"] = str(args.dataset)
    report["samples_csv"] = str(args.samples_csv_out)
    report["target_vessel_parameter_file_updated"] = False
    report["target_vessel_physical_validation_claimed"] = False

    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    write_samples_csv(args.samples_csv_out, samples)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
