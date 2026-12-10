"""Build a conditional shallow-water resistance-only envelope for the 1,000 t design."""

from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path
from typing import Any

import yaml

from shipnav.ship_model.holtrop_mennen_1984 import estimate_holtrop_mennen_1984
from shipnav.ship_model.mmg_shallow_water import (
    VALIDATED_H_OVER_T_RANGE,
    build_shallow_water_resistance_envelope,
)
from shipnav.ship_model.target_holtrop_scenarios import (
    DEFAULT_DESIGN_BASIS,
    SPEED_GRID_MPS,
    build_target_scenarios,
    derive_density_loading_condition,
    load_target_geometry,
)

DEFAULT_DEPTH_RATIOS = (19.3, 4.0, 3.0, 2.0, 1.5, 1.2)
DEFAULT_SPEEDS_MPS = (2.0, 3.0, 4.0, 4.5, 5.0, 6.0)


def select_median_holtrop_scenario(geometry: dict[str, Any]):
    """Select the existing median deep-water resistance scenario reproducibly."""
    scenarios = build_target_scenarios(geometry)
    scored = []
    for index, parameters in enumerate(scenarios):
        resistance = [
            estimate_holtrop_mennen_1984(speed, parameters).resistance_total_n
            for speed in SPEED_GRID_MPS
        ]
        scored.append((sum(resistance) / len(resistance), index, parameters))
    scored.sort(key=lambda item: item[0])
    _, selected_index, selected = scored[len(scored) // 2]
    return selected_index, selected, len(scenarios)


def build_target_report(
    design_basis: Path,
    h_over_t_values: tuple[float, ...] = DEFAULT_DEPTH_RATIOS,
    speeds_mps: tuple[float, ...] = DEFAULT_SPEEDS_MPS,
) -> dict[str, Any]:
    reference_geometry = load_target_geometry(design_basis)

    water_domains = {}
    deep_water_scenarios = {}
    for domain, density in (
        ("freshwater_inland_assumption", 1000.0),
        ("seawater_coastal_assumption", 1025.0),
    ):
        domain_geometry = derive_density_loading_condition(
            reference_geometry,
            density,
        )
        selected_index, selected_parameters, scenario_count = (
            select_median_holtrop_scenario(domain_geometry)
        )
        envelope = build_shallow_water_resistance_envelope(
            speeds_mps,
            selected_parameters,
            h_over_t_values,
        )
        loading_adjustment = {
            "reference_density_kg_m3": reference_geometry["water_density_kg_m3"],
            "reference_draft_m": reference_geometry["draft_m"],
            "domain_density_kg_m3": density,
            "domain_draft_m": domain_geometry["draft_m"],
            "domain_displacement_volume_m3": (
                domain_geometry["displacement_volume_m3"]
            ),
            "Cb_held_constant": domain_geometry["Cb"],
            "draft_change_percent": (
                100.0
                * (
                    domain_geometry["draft_m"]
                    / reference_geometry["draft_m"]
                    - 1.0
                )
            ),
            "method": (
                "fixed_displacement_mass_and_hull_form_constant_Cb; "
                "volume=mass/rho; draft=volume/(Lpp*B*Cb)"
            ),
        }
        deep_water_scenarios[domain] = {
            "scenario_id": f"holtrop_1984_{selected_index:03d}",
            "scenario_count_screened": scenario_count,
            "parameters": selected_parameters.__dict__,
        }
        water_domains[domain] = {
            "density_kg_m3": density,
            "density_status": "provisional_environmental_assumption",
            "loading_condition": domain_geometry,
            "hydrostatic_density_adjustment": loading_adjustment,
            "deep_water_holtrop_scenario_id": (
                f"holtrop_1984_{selected_index:03d}"
            ),
            "envelope": envelope,
        }

    return {
        "schema_version": 1,
        "status": "conditional_shallow_water_resistance_only_not_target_validation",
        "reference_target_geometry": reference_geometry,
        "deep_water_holtrop_scenarios_by_water_domain": deep_water_scenarios,
        "deep_water_scenario_selection": (
            "separately selected median of mean deep-water Holtrop resistance "
            "for each density-adjusted loading condition"
        ),
        "source_method": {
            "paper": (
                "Zhang et al. (2025), Towards autonomous inland shipping: "
                "a manoeuvring model in confined waterways"
            ),
            "doi": "10.1080/17445302.2024.2358284",
            "equation": "Eq. (6): Dk = 0.644 * (H/T)^(-1.72)",
            "underlying_reference": "Millward (1989)",
            "published_validation_depth_ratios": list(VALIDATED_H_OVER_T_RANGE),
        },
        "speed_grid_mps": list(speeds_mps),
        "h_over_t_scenarios": list(h_over_t_values),
        "water_domains": water_domains,
        "interpretation": (
            "This adds only the published incremental viscous-resistance term "
            "Delta R = R_friction * Dk to the deep-water Holtrop estimate. It does "
            "not modify MMG hull derivatives, added masses, propeller/rudder "
            "interactions, squat, trim or bank forces."
        ),
        "target_vessel_parameter_file_updated": False,
        "target_vessel_physical_validation_claimed": False,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    try:
        report = build_target_report(args.design_basis)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))

    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
