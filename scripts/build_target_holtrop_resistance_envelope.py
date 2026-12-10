"""Build a preliminary Holtrop-Mennen 1984 resistance envelope for target geometry."""

from __future__ import annotations

import argparse
import json
from itertools import product
from pathlib import Path
from typing import Any

import yaml

from shipnav.ship_model.holtrop_mennen_1984 import (
    HoltropMennen1984Parameters,
    build_holtrop_mennen_resistance_envelope,
    validate_holtrop_mennen_parameters,
)

DEFAULT_DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)
SPEED_GRID_MPS = (2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0)
CM_VALUES = (0.96, 0.98, 0.99)
CWP_VALUES = (0.85, 0.90, 0.95)
LCB_VALUES_PERCENT = (-2.0, 0.0, 2.0)
STERN_SHAPE_VALUES = (0.0, 10.0)
BULB_AREAS_M2 = (0.0, 4.0)


def load_target_geometry(path: Path, scenario_id: str | None = None) -> dict[str, float]:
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
        lpp = float(dimensions["lpp_m"])
    else:
        lpp = (
            float(dimensions["length_m"])
            * float(assumptions["lpp_to_reported_length_ratio"])
        )
    breadth = float(dimensions["breadth_m"])
    draft = float(dimensions["draft_m"])
    target = basis["target_requirements"]
    mass = float(target["displacement_mass_kg"])
    density = float(target["water_density_kg_m3"]["value"])
    volume = mass / density
    cb = volume / (lpp * breadth * draft)
    return {
        "Lpp_m": lpp,
        "B_m": breadth,
        "draft_m": draft,
        "displacement_mass_kg": mass,
        "water_density_kg_m3": density,
        "displacement_volume_m3": volume,
        "Cb": cb,
    }


def build_target_scenarios(geometry: dict[str, float]) -> list[HoltropMennen1984Parameters]:
    scenarios = []
    for cm, cwp, lcb, stern, bulb_area in product(
        CM_VALUES,
        CWP_VALUES,
        LCB_VALUES_PERCENT,
        STERN_SHAPE_VALUES,
        BULB_AREAS_M2,
    ):
        scenarios.append(
            HoltropMennen1984Parameters(
                lpp_m=geometry["Lpp_m"],
                breadth_m=geometry["B_m"],
                draft_m=geometry["draft_m"],
                displacement_volume_m3=geometry["displacement_volume_m3"],
                block_coefficient=geometry["Cb"],
                midship_coefficient=cm,
                waterplane_area_coefficient=cwp,
                lcb_percent_lwl=lcb,
                stern_shape_factor=stern,
                bulb_transverse_area_m2=bulb_area,
                bulb_center_height_m=(
                    0.0 if bulb_area == 0.0 else 0.2 * geometry["draft_m"]
                ),
                transom_area_m2=0.0,
                appendage_wetted_area_m2=0.0,
                appendage_form_factor=1.5,
                water_density_kg_m3=geometry["water_density_kg_m3"],
                kinematic_viscosity_m2_s=1.19e-6,
                forward_draft_m=geometry["draft_m"],
            )
        )
    return scenarios


def build_report(geometry: dict[str, float]) -> dict[str, Any]:
    scenarios = build_target_scenarios(geometry)
    domain_reports = [
        validate_holtrop_mennen_parameters(parameters)
        for parameters in scenarios
    ]
    envelope = build_holtrop_mennen_resistance_envelope(
        SPEED_GRID_MPS,
        scenarios,
    )
    return {
        "schema_version": 1,
        "status": "preliminary_deep_water_resistance_prior_not_target_identification",
        "method": "Holtrop_Mennen_1984",
        "target_geometry": geometry,
        "empirical_method_domain": {
            "L_over_B": {
                "minimum": min(item["L_over_B"] for item in domain_reports),
                "maximum": max(item["L_over_B"] for item in domain_reports),
                "typical_range": [3.9, 15.0],
            },
            "B_over_T": {
                "minimum": min(item["B_over_T"] for item in domain_reports),
                "maximum": max(item["B_over_T"] for item in domain_reports),
                "typical_range": [2.1, 4.0],
            },
            "C_P": {
                "minimum": min(item["C_P"] for item in domain_reports),
                "maximum": max(item["C_P"] for item in domain_reports),
                "typical_range": [0.55, 0.85],
            },
            "status": "inside_typical_regression_domain_for_all_scenarios",
        },
        "scenario_grid": {
            "C_M": list(CM_VALUES),
            "C_WP": list(CWP_VALUES),
            "LCB_percent_LWL": list(LCB_VALUES_PERCENT),
            "stern_shape_factor": list(STERN_SHAPE_VALUES),
            "bulb_transverse_area_m2": list(BULB_AREAS_M2),
            "transom_area_m2": 0.0,
            "appendage_wetted_area_m2": 0.0,
            "scenario_count": len(scenarios),
        },
        "speed_grid_mps": list(SPEED_GRID_MPS),
        "resistance_envelope": envelope,
        "mmg_conversion": {
            "R0_prime_definition": (
                "R_T / (0.5 * rho * Lpp * draft * U^2)"
            ),
            "per_scenario_curves_included": True,
            "speed_interpolation": "linear_between_Holtrop_sample_points",
        },
        "assumptions": {
            "water_density_kg_m3": geometry["water_density_kg_m3"],
            "kinematic_viscosity_m2_s": 1.19e-6,
            "bulb_scenarios": (
                "no bulb and a modest 4 m2 transverse bulb-area scenario; "
                "the bulb geometry is not known"
            ),
            "stern_shape_scenarios": (
                "normal and U-shaped afterbody factors; no stern drawing is available"
            ),
            "LCB_scenarios": (
                "minus 2, 0 and plus 2 percent of LWL relative to amidships; "
                "not measured target LCB"
            ),
            "appendage_resistance": "excluded until appendage geometry is identified",
            "transom_resistance": "excluded until immersed transom area is known",
        },
        "sources": [
            {
                "title": "An approximate power prediction method",
                "authors": "J. Holtrop and G.G.J. Mennen",
                "year": 1982,
                "journal": "International Shipbuilding Progress 29(335), 166-170",
            },
            {
                "title": "A statistical re-analysis of resistance and propulsion data",
                "author": "J. Holtrop",
                "year": 1984,
                "journal": "International Shipbuilding Progress 31(363), 272-276",
            },
            {
                "formula_crosscheck": (
                    "Engineering Bible Holtrop-Mennen 1982/1984 formula and "
                    "worked-example notes, updated 2026-11"
                ),
                "url": "https://engineeringbible.com/maritime/holtrop-mennen/",
            },
        ],
        "decisions": {
            "target_resistance_identified": False,
            "resistance_curve_is_measured": False,
            "deep_water_only": True,
            "shallow_water_or_bank_correction_included": False,
            "appendage_resistance_identified": False,
            "target_mmg_configuration_updated": False,
        },
        "next_step": (
            "Use the R0-prime scenario curves for conditional single-screw MMG "
            "sensitivity runs, then couple them to the 45-case Wageningen propeller "
            "envelope. Keep resistance, hull-form and propulsion scenarios joint "
            "rather than selecting a single unvalidated curve."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--scenario-id")
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()
    try:
        geometry = load_target_geometry(args.design_basis, args.scenario_id)
        report = build_report(geometry)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    report["source_design_basis"] = str(args.design_basis)
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
