"""Build a combined target MMG hull-derivative and added-mass prior package."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import yaml

from shipnav.ship_model.mmg_added_mass_prior import DEFAULT_KZZ_OVER_LPP
from shipnav.ship_model.mmg_empirical_prior import (
    DEFAULT_DATASET,
    load_public_mmg_prior_dataset,
)
from shipnav.ship_model.mmg_target_prior_package import build_target_mmg_prior_package

DEFAULT_DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def load_geometry(path: Path, scenario_id: str | None = None) -> dict[str, float]:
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
    volume = displacement_mass_kg / density
    cb = volume / (lpp_m * breadth_m * draft_m)
    return {
        "lpp_m": lpp_m,
        "breadth_m": breadth_m,
        "draft_m": draft_m,
        "displacement_mass_kg": displacement_mass_kg,
        "water_density_kg_m3": density,
        "L_over_B": lpp_m / breadth_m,
        "B_over_d": breadth_m / draft_m,
        "C_B": cb,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--scenario-id")
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    try:
        dataset = load_public_mmg_prior_dataset(args.dataset)
        geometry = load_geometry(args.design_basis, args.scenario_id)
        report: dict[str, Any] = build_target_mmg_prior_package(
            dataset,
            lpp_m=geometry["lpp_m"],
            breadth_m=geometry["breadth_m"],
            draft_m=geometry["draft_m"],
            displacement_mass_kg=geometry["displacement_mass_kg"],
            water_density_kg_m3=geometry["water_density_kg_m3"],
        )
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))

    report["source_design_basis"] = str(args.design_basis)
    report["source_empirical_dataset"] = str(args.dataset)
    report["yaw_gyration_cross_reference"] = DEFAULT_KZZ_OVER_LPP
    report["target_vessel_parameter_file_updated"] = False
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
