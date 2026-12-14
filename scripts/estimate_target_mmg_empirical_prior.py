"""Estimate a deep-water, single-screw/single-rudder MMG prior from public cases."""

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

DEFAULT_DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def load_target_geometry_features(
    path: Path,
    scenario_id: str | None = None,
) -> dict[str, float]:
    basis = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(basis, dict):
        raise ValueError("design basis root must be a mapping")
    selected_id = scenario_id or basis.get("working_geometry_candidate")
    scenarios = basis.get("scenarios", [])
    scenario = next(
        (item for item in scenarios if item.get("id") == selected_id),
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
    displacement_mass_kg = float(target["displacement_mass_kg"])
    density = float(target["water_density_kg_m3"]["value"])
    displacement_volume_m3 = displacement_mass_kg / density
    cb = displacement_volume_m3 / (lpp_m * breadth_m * draft_m)

    return {
        "L_over_B": lpp_m / breadth_m,
        "B_over_d": breadth_m / draft_m,
        "C_B": cb,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--scenario-id")
    parser.add_argument("--top-k", type=int)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    try:
        dataset = load_public_mmg_prior_dataset(args.dataset)
        features = load_target_geometry_features(
            args.design_basis,
            scenario_id=args.scenario_id,
        )
        report: dict[str, Any] = estimate_public_mmg_prior(
            dataset,
            target_features=features,
            top_k=args.top_k,
        )
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))

    report["target_design_basis"] = str(args.design_basis)
    report["empirical_dataset"] = str(args.dataset)
    report["target_vessel_parameter_file_updated"] = False
    report["target_vessel_physical_validation_claimed"] = False
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
