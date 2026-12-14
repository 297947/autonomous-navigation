"""Build a preliminary Holtrop-Mennen 1984 resistance envelope for target geometry."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import yaml

from shipnav.ship_model.holtrop_mennen_1984 import (
    build_holtrop_mennen_resistance_envelope,
    validate_holtrop_mennen_parameters,
)
from shipnav.ship_model.target_holtrop_scenarios import (
    BULB_AREAS_M2,
    CM_VALUES,
    CWP_VALUES,
    DEFAULT_DESIGN_BASIS,
    LCB_VALUES_PERCENT,
    SPEED_GRID_MPS,
    STERN_SHAPE_VALUES,
    build_target_scenarios,
    load_target_geometry,
)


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
