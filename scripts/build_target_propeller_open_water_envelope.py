"""Build a transparent B-series propeller open-water design envelope.

The tool combines a public empirical Dp/d geometry prior with the published
Wageningen B-series KT/KQ polynomials. It does not choose a target propeller,
shaft RPM, CPP pitch, or propulsion architecture.
"""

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
from shipnav.ship_model.wageningen_b_series import (
    DEFAULT_J_DOMAIN,
    WageningenBSeriesGeometry,
    build_open_water_polynomial,
    evaluate_wageningen_b_series_full_scale,
)

DEFAULT_DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)
BLADE_COUNTS = (4, 5, 6)
EXPANDED_AREA_RATIOS = (0.55, 0.70, 0.85)
PITCH_DIAMETER_RATIOS = (0.7, 0.9, 1.0, 1.1, 1.3)
ADVANCE_RATIO_SAMPLES = (0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.5)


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
    target = basis["target_requirements"]
    mass = float(target["displacement_mass_kg"])
    density = float(target["water_density_kg_m3"]["value"])
    breadth = float(dimensions["breadth_m"])
    draft = float(dimensions["draft_m"])
    volume = mass / density
    return {
        "lpp_m": lpp,
        "breadth_m": breadth,
        "draft_m": draft,
        "displacement_mass_kg": mass,
        "water_density_kg_m3": density,
        "displacement_volume_m3": volume,
        "Cb": volume / (lpp * breadth * draft),
    }


def _curve_payload(curve: Any) -> dict[str, Any]:
    return {
        "curve_id": curve.curve_id,
        "kt_coefficients_ascending_J_power": list(curve.kt_coefficients),
        "kq_coefficients_ascending_J_power": list(curve.kq_coefficients),
        "J_domain": [curve.j_min, curve.j_max],
    }


def build_report(
    geometry: dict[str, float],
    dataset: Any,
) -> dict[str, Any]:
    features = {
        "L_over_B": geometry["lpp_m"] / geometry["breadth_m"],
        "B_over_d": geometry["breadth_m"] / geometry["draft_m"],
        "C_B": geometry["Cb"],
    }
    prior = estimate_public_mmg_prior(dataset, features)
    if prior["status"] != "in_domain_empirical_prior":
        raise ValueError("target geometry is outside the S1-S20 empirical feature domain")

    dp_prior = prior[
        "auxiliary_geometry_ratio_priors_not_for_automatic_geometry_design"
    ]["D_p_over_d"]
    dpd_mean = float(dp_prior["weighted_mean"])
    dpd_min = float(dp_prior["neighbor_min"])
    dpd_max = float(dp_prior["neighbor_max"])
    draft = geometry["draft_m"]
    diameter = dpd_mean * draft
    diameter_range = [dpd_min * draft, dpd_max * draft]

    scenarios = []
    for blade_count in BLADE_COUNTS:
        for ear in EXPANDED_AREA_RATIOS:
            for pd in PITCH_DIAMETER_RATIOS:
                prop_geometry = WageningenBSeriesGeometry(
                    blade_count=blade_count,
                    pitch_diameter_ratio=pd,
                    expanded_area_ratio=ear,
                )
                model_curve = build_open_water_polynomial(prop_geometry)
                full_scale_curve = build_open_water_polynomial(
                    prop_geometry,
                    diameter_m=diameter,
                    apply_full_scale_correction=True,
                )
                full_scale_samples = []
                for advance_ratio in ADVANCE_RATIO_SAMPLES:
                    point, correction = evaluate_wageningen_b_series_full_scale(
                        advance_ratio,
                        prop_geometry,
                        diameter_m=diameter,
                    )
                    full_scale_samples.append(
                        {
                            "J": advance_ratio,
                            "KT": point.kt,
                            "KQ": point.kq,
                            "eta0": point.efficiency,
                            "loaded_ahead_condition": point.loaded_ahead_condition,
                        }
                    )
                scenarios.append(
                    {
                        "scenario_id": (
                            f"B{blade_count}_EAR{ear:.2f}_PD{pd:.2f}"
                        ),
                        "propeller_geometry": {
                            "blade_count": blade_count,
                            "expanded_area_ratio": ear,
                            "pitch_diameter_ratio": pd,
                        },
                        "diameter_prior_m": {
                            "central": diameter,
                            "minimum": diameter_range[0],
                            "maximum": diameter_range[1],
                            "source_Dp_over_d": {
                                "weighted_mean": dpd_mean,
                                "neighbor_min": dpd_min,
                                "neighbor_max": dpd_max,
                            },
                        },
                        "model_reference_curve": _curve_payload(model_curve),
                        "full_scale_ittc78_curve": _curve_payload(full_scale_curve),
                        "full_scale_open_water_samples_at_central_diameter": (
                            full_scale_samples
                        ),
                    }
                )

    reference_id = "B4_EAR0.70_PD1.00"
    reference = next(item for item in scenarios if item["scenario_id"] == reference_id)
    return {
        "schema_version": 1,
        "status": "provisional_propeller_open_water_design_envelope_not_target_selection",
        "source_geometry": geometry,
        "target_geometry_features": features,
        "propeller_diameter_prior": {
            "source": "Yoshimura_2025_S1_S20_nearest_cases",
            "ratio": "D_p_over_d",
            "central_ratio": dpd_mean,
            "neighbor_ratio_range": [dpd_min, dpd_max],
            "diameter_m": {
                "central": diameter,
                "minimum": diameter_range[0],
                "maximum": diameter_range[1],
            },
            "interpretation": (
                "Empirical geometry prior only; not a measured target propeller diameter."
            ),
        },
        "wageningen_b_series_source": {
            "primary_reference": (
                "Oosterveld & van Oossanen (1975), Further computer-analyzed "
                "data of the Wageningen B-screw series, Table 5"
            ),
            "doi": "10.3233/ISP-1975-2225102",
            "public_coefficient_replica": (
                "cybergalactic/MSS LIBRARY/modeling/utiles/WageningData.txt"
            ),
            "coefficient_counts": {"KT": 39, "KQ": 47},
            "reference_reynolds_number": 2.0e6,
            "published_geometry_domain": {
                "blade_count": [2, 7],
                "expanded_area_ratio": [0.30, 1.05],
                "pitch_diameter_ratio": [0.5, 1.4],
                "advance_ratio": list(DEFAULT_J_DOMAIN),
            },
        },
        "full_scale_correction": {
            "method": "ITTC_1978_section_drag_correction_as_used_by_Holtrop_Mennen_1982",
            "blade_roughness_m": 30.0e-6,
            "status": "applied_to_candidate_curves",
            "roughness_is_measured_target_value": False,
        },
        "scenario_count": len(scenarios),
        "scenario_grid": {
            "blade_counts": list(BLADE_COUNTS),
            "expanded_area_ratios": list(EXPANDED_AREA_RATIOS),
            "pitch_diameter_ratios": list(PITCH_DIAMETER_RATIOS),
            "advance_ratio_samples": list(ADVANCE_RATIO_SAMPLES),
        },
        "illustrative_reference_case_not_selected": reference,
        "scenarios": scenarios,
        "unresolved_target_inputs": [
            "confirmed propeller count and shaft arrangement",
            "actual blade count, expanded area ratio and pitch-diameter ratio",
            "actual propeller diameter and aperture/clearance",
            "shaft RPM and engine load curve",
            "controllable-pitch operating schedule if applicable",
            "target resistance curve and service speed",
            "target-specific propeller-hull interaction and wake distribution",
            "cavitation and strength assessment",
        ],
        "decisions": {
            "propulsion_architecture_selected": False,
            "propeller_geometry_selected": False,
            "shaft_rpm_selected": False,
            "target_open_water_curve_authorized_for_final_simulation": False,
            "target_physical_validation_claimed": False,
        },
        "next_step": (
            "Use the 36 curves for propulsion sensitivity and preliminary sizing. "
            "Do not insert one curve into the target MMG configuration until the "
            "shaft/propeller architecture and operating point are evidenced."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--scenario-id")
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    try:
        geometry = load_target_geometry(args.design_basis, args.scenario_id)
        dataset = load_public_mmg_prior_dataset(args.dataset)
        report = build_report(geometry, dataset)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))

    report["source_design_basis"] = str(args.design_basis)
    report["source_empirical_dataset"] = str(args.dataset)
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
