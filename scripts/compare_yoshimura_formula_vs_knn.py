"""Compare the published Yoshimura formula baseline with the S1-S20 kNN prior."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import yaml

from shipnav.ship_model.mmg_empirical_prior import (
    DEFAULT_DATASET,
    estimate_public_mmg_prior,
    load_public_mmg_prior_dataset,
)
from shipnav.ship_model.mmg_yoshimura_regression import (
    compare_yoshimura_formula_with_empirical_prior,
    estimate_yoshimura_2025_published_regression,
)

DEFAULT_DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def load_geometry(
    path: Path,
    scenario_id: str | None = None,
) -> dict[str, float]:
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
    breadth_m = float(dimensions["breadth_m"])
    draft_m = float(dimensions["draft_m"])
    target = basis["target_requirements"]
    displacement_mass = float(target["displacement_mass_kg"])
    density = float(target["water_density_kg_m3"]["value"])
    cb = displacement_mass / density / (lpp_m * breadth_m * draft_m)
    return {
        "lpp_m": lpp_m,
        "breadth_m": breadth_m,
        "draft_m": draft_m,
        "Cb": cb,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--scenario-id")
    parser.add_argument(\n        "--vessel-category",\n        choices=("merchant", "fishing"),\n        default="merchant",\n    )
    parser.add_argument("--one-minus-w-p", type=float)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    try:
        geometry = load_geometry(args.design_basis, args.scenario_id)
        dataset = load_public_mmg_prior_dataset(args.dataset)
        features = {
            "L_over_B": geometry["lpp_m"] / geometry["breadth_m"],
            "B_over_d": geometry["breadth_m"] / geometry["draft_m"],
            "C_B": geometry["Cb"],
        }
        empirical_prior = estimate_public_mmg_prior(dataset, features)
        formula = estimate_yoshimura_2025_published_regression(
            lpp_m=geometry["lpp_m"],
            breadth_m=geometry["breadth_m"],
            draft_m=geometry["draft_m"],
            block_coefficient=geometry["Cb"],
            vessel_category=args.vessel_category,
            trim_over_mean_draft=0.0,
            one_minus_w_p=args.one_minus_w_p,
        )
        comparison = compare_yoshimura_formula_with_empirical_prior(
            formula,
            empirical_prior,
        )
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))

    report: dict[str, Any] = {
        "schema_version": 1,
        "status": "independent_published_formula_vs_knn_prior_comparison",
        "target_geometry": geometry,
        "geometry_features": features,
        "published_formula_prior": formula,
        "public_s1_s20_knn_prior": empirical_prior,
        "cross_check": comparison,
        "target_vessel_parameter_file_updated": False,
        "target_vessel_physical_validation_claimed": False,
    }
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
