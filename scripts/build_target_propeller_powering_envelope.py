"""Couple target resistance, B-series curves and wake/thrust priors into a powering envelope."""

from __future__ import annotations

import argparse
import json
from collections.abc import Mapping
from pathlib import Path
from statistics import median
from typing import Any

import yaml

from scripts.build_target_holtrop_resistance_envelope import (
    SPEED_GRID_MPS,
    build_target_scenarios,
    load_target_geometry,
)
from shipnav.ship_model.holtrop_mennen_1984 import (
    build_holtrop_mennen_resistance_envelope,
)
from shipnav.ship_model.mmg_empirical_prior import (
    DEFAULT_DATASET,
    estimate_public_mmg_prior,
    load_public_mmg_prior_dataset,
)
from shipnav.ship_model.propeller_powering import (
    solve_single_screw_propeller_operating_point,
)
from shipnav.ship_model.wageningen_b_series import (
    WageningenBSeriesGeometry,
    build_open_water_polynomial,
)

DEFAULT_DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)
BLADE_COUNTS = (4, 5, 6)
EXPANDED_AREA_RATIOS = (0.55, 0.70, 0.85)
PITCH_DIAMETER_RATIOS = (0.7, 0.9, 1.0, 1.1, 1.3)
WAKE_FRACTION_SCENARIOS = (0.173, 0.443, 0.599)
THRUST_DEDUCTION_METHODS = (
    "Heckscher_single_screw_cargo",
    "Danckwardt_single_screw_cargo",
    "Holtrop_Mennen_1982_single_screw",
)
RELATIVE_ROTATIVE_EFFICIENCY_DEFAULT = 0.99
SHAFT_EFFICIENCY_DEFAULT = 0.99
CV_TO_W = 735.49875
KNOT_TO_MPS = 0.514444
JICA_ENGINE_POWER_REFERENCE_W = (
    2.0 * 135.0 * CV_TO_W,
    2.0 * 225.0 * CV_TO_W,
)
JICA_NEAR_1000_DWT_ENGINE_POWER_REFERENCE_W = (
    408.0 * CV_TO_W,
    450.0 * CV_TO_W,
)
JICA_NEAR_1000_DWT_SPEEDS_MPS = (
    8.8 * KNOT_TO_MPS,
    (16.7 / 3.6),
    9.2 * KNOT_TO_MPS,
    10.0 * KNOT_TO_MPS,
)
TARGET_POWERING_SPEED_GRID_MPS = tuple(
    sorted(set(SPEED_GRID_MPS + JICA_NEAR_1000_DWT_SPEEDS_MPS))
)


def _percentiles(values: list[float]) -> dict[str, float]:
    ordered = sorted(values)
    if not ordered:
        raise ValueError("cannot summarize an empty operating-point set")
    return {
        "minimum": ordered[0],
        "median": float(median(ordered)),
        "maximum": ordered[-1],
    }


def estimate_propeller_thrust_deduction_scenarios(
    geometry: dict[str, float],
    resistance_parameters: Mapping[str, Any] | Any,
    propeller_diameter_m: float,
) -> list[dict[str, float | str]]:
    """Estimate propeller t_P using three published single-screw cargo correlations.

    This is deliberately separate from Yoshimura's 1-t_R rudder interaction
    coefficient. The latter is used by the rudder-force model and must never be
    substituted for propeller thrust deduction t_P.
    """
    cb = float(geometry["Cb"])
    cm_value = (
        resistance_parameters["midship_coefficient"]
        if isinstance(resistance_parameters, Mapping)
        else resistance_parameters.midship_coefficient
    )
    cm = float(cm_value)
    cp = cb / cm
    length = float(geometry["Lpp_m"])
    breadth = float(geometry["B_m"])
    draft = float(geometry["draft_m"])
    diameter = float(propeller_diameter_m)

    estimates = (
        (
            "Heckscher_single_screw_cargo",
            0.5 * cp - 0.12,
        ),
        (
            "Danckwardt_single_screw_cargo",
            0.5 * cb - 0.15,
        ),
        (
            "Holtrop_Mennen_1982_single_screw",
            (
                0.001979 * length / (breadth * (1.0 - cp))
                + 1.0585 * breadth / length
                - 0.00524
                - 0.1418 * diameter**2 / (breadth * draft)
            ),
        ),
    )
    result = []
    for method, value in estimates:
        if not 0.0 <= value < 1.0:
            raise ValueError(
                f"{method} produced nonphysical propeller t_P={value:.6g}"
            )
        result.append({"method": method, "t_P": float(value)})
    return result


def _target_features(geometry: dict[str, float]) -> dict[str, float]:
    return {
        "L_over_B": geometry["Lpp_m"] / geometry["B_m"],
        "B_over_d": geometry["B_m"] / geometry["draft_m"],
        "C_B": geometry["Cb"],
    }


def _select_resistance_scenarios(
    envelope: dict[str, Any],
) -> list[dict[str, Any]]:
    scored = []
    for scenario in envelope["scenarios"]:
        mean_resistance = sum(
            point["resistance_total_n"] for point in scenario["resistance_curve"]
        ) / len(scenario["resistance_curve"])
        scored.append((mean_resistance, scenario))
    scored.sort(key=lambda item: item[0])
    return [
        scored[0][1],
        scored[len(scored) // 2][1],
        scored[-1][1],
    ]


def build_report(
    geometry: dict[str, float],
    dataset: Any,
    speeds_mps: tuple[float, ...] = TARGET_POWERING_SPEED_GRID_MPS,
) -> dict[str, Any]:
    features = _target_features(geometry)
    empirical_prior = estimate_public_mmg_prior(dataset, features)
    if empirical_prior["status"] != "in_domain_empirical_prior":
        raise ValueError("target geometry is outside the S1-S20 empirical feature domain")

    diameter_prior = empirical_prior[
        "auxiliary_geometry_ratio_priors_not_for_automatic_geometry_design"
    ]["D_p_over_d"]
    diameter_ratio_mean = float(diameter_prior["weighted_mean"])
    diameter_ratio_min = float(diameter_prior["neighbor_min"])
    diameter_ratio_max = float(diameter_prior["neighbor_max"])
    draft = geometry["draft_m"]
    diameter = diameter_ratio_mean * draft

    hull_scenarios = build_target_scenarios(geometry)
    resistance_envelope = build_holtrop_mennen_resistance_envelope(
        speeds_mps,
        hull_scenarios,
    )
    resistance_cases = _select_resistance_scenarios(resistance_envelope)

    propeller_cases = []
    for blade_count in BLADE_COUNTS:
        for ear in EXPANDED_AREA_RATIOS:
            for pd in PITCH_DIAMETER_RATIOS:
                prop_geometry = WageningenBSeriesGeometry(
                    blade_count=blade_count,
                    pitch_diameter_ratio=pd,
                    expanded_area_ratio=ear,
                )
                curve = build_open_water_polynomial(
                    prop_geometry,
                    diameter_m=diameter,
                    apply_full_scale_correction=True,
                )
                propeller_cases.append(
                    {
                        "scenario_id": f"B{blade_count}_EAR{ear:.2f}_PD{pd:.2f}",
                        "geometry": prop_geometry,
                        "curve": curve,
                    }
                )

    deduction_scenarios_by_resistance = []
    for resistance_case in resistance_cases:
        deduction_scenarios = estimate_propeller_thrust_deduction_scenarios(
            geometry,
            resistance_case["parameters"],
            diameter,
        )
        deduction_scenarios_by_resistance.append(
            {
                "resistance_scenario_id": resistance_case["scenario_id"],
                "methods": deduction_scenarios,
            }
        )

    total_per_speed = (
        len(resistance_cases)
        * len(propeller_cases)
        * len(WAKE_FRACTION_SCENARIOS)
        * len(THRUST_DEDUCTION_METHODS)
    )
    speed_summaries = []
    for speed_index, speed in enumerate(speeds_mps):
        solved = []
        failure_reasons: dict[str, int] = {}
        for resistance_case, deduction_record in zip(
            resistance_cases,
            deduction_scenarios_by_resistance,
        ):
            resistance_point = resistance_case["resistance_curve"][speed_index]
            resistance = float(resistance_point["resistance_total_n"])
            parameters = resistance_case["parameters"]
            cp = geometry["Cb"] / float(parameters["midship_coefficient"])
            ear = None
            for propeller_case in propeller_cases:
                prop_geometry = propeller_case["geometry"]
                ear = prop_geometry.expanded_area_ratio
                eta_r = (
                    0.9922
                    - 0.05908 * ear
                    + 0.07424 * (
                        cp - 0.0225 * float(parameters["lcb_percent_lwl"])
                    )
                )
                eta_r = max(0.90, min(1.10, eta_r))
                for wake in WAKE_FRACTION_SCENARIOS:
                    for deduction_record_item in deduction_record["methods"]:
                        deduction = float(deduction_record_item["t_P"])
                        result = solve_single_screw_propeller_operating_point(
                            ship_speed_mps=speed,
                            resistance_total_n=resistance,
                            propeller_diameter_m=diameter,
                            water_density_kg_m3=geometry["water_density_kg_m3"],
                            wake_fraction=wake,
                            thrust_deduction=deduction,
                            open_water_curve=propeller_case["curve"],
                            relative_rotative_efficiency=eta_r,
                            shaft_efficiency=SHAFT_EFFICIENCY_DEFAULT,
                        )
                        if result.status == "solved":
                            solved.append(
                                {
                                    "shaft_power_w": float(result.shaft_power_w),
                                    "shaft_rpm": float(result.shaft_rate_rpm),
                                    "advance_ratio": float(result.advance_ratio),
                                    "eta0": float(result.open_water_efficiency),
                                    "etaH": result.hull_efficiency,
                                    "etaR": result.relative_rotative_efficiency,
                                    "wake_fraction": wake,
                                    "thrust_deduction_t_P": deduction,
                                    "thrust_deduction_method": deduction_record_item[
                                        "method"
                                    ],
                                    "propeller_case": propeller_case["scenario_id"],
                                    "resistance_case": resistance_case["scenario_id"],
                                    "power_balance_error": abs(
                                        float(result.power_balance_relative_error)
                                    ),
                                }
                            )
                        else:
                            reason = result.reason or result.status
                            failure_reasons[reason] = failure_reasons.get(reason, 0) + 1

        power_values = [item["shaft_power_w"] for item in solved]
        rpm_values = [item["shaft_rpm"] for item in solved]
        eta_values = [item["eta0"] for item in solved]
        low_power, high_power = JICA_ENGINE_POWER_REFERENCE_W
        near_1000_low, near_1000_high = (
            JICA_NEAR_1000_DWT_ENGINE_POWER_REFERENCE_W
        )
        speed_summaries.append(
            {
                "speed_mps": speed,
                "speed_kn": speed * 1.943844492,
                "candidate_count": total_per_speed,
                "solved_count": len(solved),
                "no_solution_count": total_per_speed - len(solved),
                "feasible_fraction": len(solved) / total_per_speed,
                "shaft_power_w": _percentiles(power_values) if solved else None,
                "shaft_rpm": _percentiles(rpm_values) if solved else None,
                "open_water_efficiency": _percentiles(eta_values) if solved else None,
                "power_vs_jica_reference_bracket": {
                    "reference_low_w": low_power,
                    "reference_high_w": high_power,
                    "below_low_count": sum(value < low_power for value in power_values),
                    "within_bracket_count": sum(
                        low_power <= value <= high_power for value in power_values
                    ),
                    "above_high_count": sum(value > high_power for value in power_values),
                    "note": (
                        "2x135 CV to 2x225 CV is a JICA VIWA class engine-power "
                        "reference only, not confirmed target installed power."
                    ),
                },
                "power_vs_near_1000_dwt_operating_reference_band": {
                    "reference_low_w": near_1000_low,
                    "reference_high_w": near_1000_high,
                    "below_low_count": sum(
                        value < near_1000_low for value in power_values
                    ),
                    "within_bracket_count": sum(
                        near_1000_low <= value <= near_1000_high
                        for value in power_values
                    ),
                    "above_high_count": sum(
                        value > near_1000_high for value in power_values
                    ),
                    "note": (
                        "408 CV to 450 CV is the reported total power span for "
                        "selected 993-1046 DWT sea/sea-river examples; it is not "
                        "the target engine specification."
                    ),
                },
                "maximum_power_balance_relative_error": (
                    max(item["power_balance_error"] for item in solved)
                    if solved
                    else None
                ),
                "no_solution_reasons": failure_reasons,
            }
        )

    return {
        "schema_version": 1,
        "status": "conditional_single_screw_fixed_pitch_powering_envelope_not_target_selection",
        "target_geometry": geometry,
        "target_geometry_features": features,
        "propeller_diameter_prior": {
            "D_p_over_d_weighted_mean": diameter_ratio_mean,
            "D_p_over_d_neighbor_range": [
                diameter_ratio_min,
                diameter_ratio_max,
            ],
            "diameter_m_central": diameter,
            "diameter_m_neighbor_range": [
                diameter_ratio_min * draft,
                diameter_ratio_max * draft,
            ],
            "status": "empirical_prior_not_measured_target_propeller",
        },
        "resistance_scenarios_used": [
            {
                "scenario_id": item["scenario_id"],
                "mean_total_resistance_n": sum(
                    point["resistance_total_n"] for point in item["resistance_curve"]
                ) / len(item["resistance_curve"]),
                "hull_form_parameters": item["parameters"],
            }
            for item in resistance_cases
        ],
        "propeller_grid": {
            "candidate_count": len(propeller_cases),
            "blade_counts": list(BLADE_COUNTS),
            "expanded_area_ratios": list(EXPANDED_AREA_RATIOS),
            "pitch_diameter_ratios": list(PITCH_DIAMETER_RATIOS),
        },
        "interaction_prior_scenarios": {
            "wake_fraction": list(WAKE_FRACTION_SCENARIOS),
            "wake_fraction_source": (
                "Yoshimura_2025_Eqs_3_10_and_3_11_inverted_from_epsilon"
            ),
            "propeller_thrust_deduction_methods": deduction_scenarios_by_resistance,
            "rudder_thrust_deduction_separation": {
                "Yoshimura_one_minus_t_R": (
                    "rudder interaction coefficient used only in the rudder model; "
                    "not a propeller t_P estimate"
                ),
                "propeller_t_P_sources": [
                    "Heckscher single-screw cargo: 0.5*Cp - 0.12",
                    "Danckwardt single-screw cargo: 0.5*Cb - 0.15",
                    "Holtrop-Mennen 1982 single-screw correlation",
                ],
            },
            "relative_rotative_efficiency": (
                "Holtrop-Mennen 1982 empirical expression from EAR, Cp and LCB, "
                "clamped to 0.90-1.10 for numerical screening"
            ),
            "shaft_efficiency": SHAFT_EFFICIENCY_DEFAULT,
            "source": "Yoshimura_2025_S1_S20_wake_and_thrust_deduction_prior",
        },
        "engine_power_reference_w": {
            "viwa_class_reference": {
                "low": JICA_ENGINE_POWER_REFERENCE_W[0],
                "high": JICA_ENGINE_POWER_REFERENCE_W[1],
                "status": "external_VIWA_class_reference_not_target_engine_specification",
            },
            "near_1000_dwt_operating_reference": {
                "low": JICA_NEAR_1000_DWT_ENGINE_POWER_REFERENCE_W[0],
                "high": JICA_NEAR_1000_DWT_ENGINE_POWER_REFERENCE_W[1],
                "status": "selected_JICA_operating_points_not_target_engine_specification",
            },
        },
        "speed_grid_mps": list(speeds_mps),
        "near_1000_dwt_reference_speeds_mps": list(
            JICA_NEAR_1000_DWT_SPEEDS_MPS
        ),
        "candidate_operating_points_per_speed": total_per_speed,
        "speed_summaries": speed_summaries,
        "limitations": [
            "Single-propeller/single-rudder fixed-pitch conditional branch only.",
            "Target shaft count and CPP/fixed-pitch architecture are not confirmed.",
            "The central propeller diameter is a geometry-conditioned empirical prior.",
            (
                "Holtrop-Mennen resistance is a deep-water calm-water prior, "
                "not measured target resistance."
            ),
            (
                "Wake is an empirical Yoshimura prior; propeller t_P is a separate "
                "three-formula empirical scenario, not a target measurement."
            ),
            (
                "Yoshimura one_minus_t_R is a rudder interaction term and is not "
                "used as propeller t_P."
            ),
            "The B-series full-scale correction assumes 30 micrometre blade roughness.",
            (
                "No engine/gearbox map, shaft RPM limit, cavitation check or blade "
                "strength check is included."
            ),
            (
                "The VIWA class and near-1,000 DWT power brackets are contextual "
                "references, not target installed power."
            ),
            (
                "The added 8.8-10.0 kn speed points are JICA operating references "
                "for nearby DWT vessels, not target speed requirements."
            ),
        ],
        "decisions": {
            "target_propeller_selected": False,
            "target_propulsion_architecture_confirmed": False,
            "target_engine_power_confirmed": False,
            "executable_target_mmg_configuration_created": False,
            "target_physical_validation_claimed": False,
        },
        "next_step": (
            "Use the powering envelope to narrow candidate propeller and speed ranges. "
            "Then create one explicitly conditional single-screw MMG simulation branch "
            "with the median resistance and prior parameters, while retaining the full "
            "uncertainty envelope for robustness analysis."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()
    try:
        geometry = load_target_geometry(args.design_basis)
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
