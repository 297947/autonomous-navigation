"""Build a conditional single-screw B-series open-water load map.

The map combines public speed/power reference points, the empirical Dp/d and
wake priors, and the 45-candidate Wageningen B-series envelope. It does not
solve ship resistance, match required thrust, or select a target propeller.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from shipnav.ship_model.mmg_empirical_prior import (
    DEFAULT_DATASET,
    estimate_public_mmg_prior,
    load_public_mmg_prior_dataset,
)
from shipnav.ship_model.propeller_open_water import (
    PropellerOperatingPoint,
    PropellerStation,
    evaluate_propeller_load,
)
from shipnav.ship_model.wageningen_b_series import (
    DEFAULT_J_DOMAIN,
    WageningenBSeriesGeometry,
    build_open_water_polynomial,
    load_wageningen_b_series_coefficients,
)

DEFAULT_DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)
DEFAULT_PROPULSION_ENVELOPE = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/propulsion_open_water_operating_map.csv"
)
BLADE_COUNTS = (4, 5, 6)
EXPANDED_AREA_RATIOS = (0.55, 0.70, 0.85)
PITCH_DIAMETER_RATIOS = (0.7, 0.9, 1.0, 1.1, 1.3)
SHAFT_RPM_SWEEP = (200, 250, 300, 350, 400, 450, 500)
CV_TO_KW = 0.73549875
KNOT_TO_MPS = 0.514444


def _weighted_quantile(values: np.ndarray, weights: np.ndarray, quantile: float) -> float:
    if not 0.0 <= quantile <= 1.0:
        raise ValueError("quantile must be in [0, 1]")
    if values.ndim != 1 or weights.ndim != 1 or values.size != weights.size:
        raise ValueError("values and weights must be matching one-dimensional arrays")
    if values.size == 0 or np.any(weights < 0.0) or np.sum(weights) <= 0.0:
        raise ValueError("weighted quantile requires non-empty values and positive weights")
    order = np.argsort(values)
    sorted_values = values[order]
    sorted_weights = weights[order] / np.sum(weights)
    cumulative = np.cumsum(sorted_weights)
    index = int(np.searchsorted(cumulative, quantile, side="left"))
    return float(sorted_values[min(index, sorted_values.size - 1)])


def load_target_inputs(
    design_basis_path: Path,
    dataset_path: Path,
) -> tuple[dict[str, float], Any, Any, dict[str, Any]]:
    basis = yaml.safe_load(design_basis_path.read_text(encoding="utf-8"))
    if not isinstance(basis, dict):
        raise ValueError("design basis root must be a mapping")
    scenario_id = basis.get("working_geometry_candidate")
    scenario = next(
        (
            item
            for item in basis.get("scenarios", [])
            if item.get("id") == scenario_id
        ),
        None,
    )
    if scenario is None:
        raise ValueError(f"working geometry scenario not found: {scenario_id}")
    dimensions = scenario["reported_dimensions"]
    assumptions = scenario.get("assumptions", {})
    lpp_m = (
        float(dimensions["lpp_m"])
        if "lpp_m" in dimensions
        else float(dimensions["length_m"])
        * float(assumptions["lpp_to_reported_length_ratio"])
    )
    target = basis["target_requirements"]
    mass = float(target["displacement_mass_kg"])
    density = float(target["water_density_kg_m3"]["value"])
    breadth = float(dimensions["breadth_m"])
    draft = float(dimensions["draft_m"])
    volume = mass / density
    geometry = {
        "lpp_m": lpp_m,
        "breadth_m": breadth,
        "draft_m": draft,
        "displacement_mass_kg": mass,
        "water_density_kg_m3": density,
        "displacement_volume_m3": volume,
        "Cb": volume / (lpp_m * breadth * draft),
    }
    operating = basis.get("operating_reference_envelope")
    if not isinstance(operating, dict):
        raise ValueError("operating_reference_envelope is required in design basis")
    dataset = load_public_mmg_prior_dataset(dataset_path)
    prior = estimate_public_mmg_prior(
        dataset,
        {
            "L_over_B": lpp_m / breadth,
            "B_over_d": breadth / draft,
            "C_B": geometry["Cb"],
        },
    )
    if prior["status"] != "in_domain_empirical_prior":
        raise ValueError("target geometry is outside the S1-S20 prior domain")
    return geometry, dataset, prior, operating


def derive_wake_fraction_cases(
    dataset: Any,
    prior: dict[str, Any],
) -> dict[str, float]:
    """Invert the Yoshimura 2025 merchant-ship epsilon/wake regression per neighbour."""
    cases = prior["neighbour_selection"]["cases"]
    index = {case_id: row for row, case_id in enumerate(dataset.case_ids)}
    epsilons = np.asarray(
        [dataset.values["epsilon"][index[item["case_id"]]] for item in cases],
        dtype=float,
    )
    weights = np.asarray([item["weight"] for item in cases], dtype=float)
    if np.any(epsilons <= 0.397 + 0.426):
        raise ValueError("neighbour epsilon cannot be inverted to a physical wake fraction")
    wakes = 1.0 - 0.426 / (epsilons - 0.397)
    if np.any(wakes < 0.0) or np.any(wakes >= 1.0):
        raise ValueError("derived propeller wake fractions must be in [0, 1)")
    return {
        "q05": _weighted_quantile(wakes, weights, 0.05),
        "median": _weighted_quantile(wakes, weights, 0.50),
        "q95": _weighted_quantile(wakes, weights, 0.95),
    }


def _quantile_summary(values: list[float]) -> dict[str, float]:
    array = np.asarray(values, dtype=float)
    return {
        "minimum": float(np.min(array)),
        "q05": float(np.quantile(array, 0.05)),
        "median": float(np.median(array)),
        "q95": float(np.quantile(array, 0.95)),
        "maximum": float(np.max(array)),
    }


def build_operating_map(
    geometry: dict[str, float],
    dataset: Any,
    prior: dict[str, Any],
    operating_reference_envelope: dict[str, Any],
    shaft_rpm_sweep: tuple[int, ...] = SHAFT_RPM_SWEEP,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    """Evaluate all B-series geometry, diameter, speed, wake and shaft-rate combinations."""
    dp_prior = prior[
        "auxiliary_geometry_ratio_priors_not_for_automatic_geometry_design"
    ]["D_p_over_d"]
    draft = geometry["draft_m"]
    diameters = (
        float(dp_prior["neighbor_min"]) * draft,
        float(dp_prior["weighted_mean"]) * draft,
        float(dp_prior["neighbor_max"]) * draft,
    )
    diameter_labels = ("empirical_minimum", "empirical_central", "empirical_maximum")

    speed_reference = operating_reference_envelope["speed_kn"]
    speeds_kn = (
        float(speed_reference["min"]),
        float(speed_reference["nominal_reference"]),
        float(speed_reference["max"]),
    )
    speed_labels = ("observed_reference_minimum", "nominal_reference", "observed_reference_maximum")
    wake_cases = derive_wake_fraction_cases(dataset, prior)
    wake_labels = ("q05", "median", "q95")
    wake_values = tuple(wake_cases[name] for name in wake_labels)

    power_reference = operating_reference_envelope["total_installed_power_kW"]
    power_min = float(power_reference["min"])
    power_max = float(power_reference["max"])
    coefficients = load_wageningen_b_series_coefficients()

    rows: list[dict[str, Any]] = []
    thrust_values: list[float] = []
    power_values: list[float] = []
    advance_values: list[float] = []
    loaded_count = 0
    candidate_count = 0

    for blade_count in BLADE_COUNTS:
        for ear in EXPANDED_AREA_RATIOS:
            for pd in PITCH_DIAMETER_RATIOS:
                candidate_count += 1
                propeller_geometry = WageningenBSeriesGeometry(
                    blade_count=blade_count,
                    pitch_diameter_ratio=pd,
                    expanded_area_ratio=ear,
                )
                for diameter_label, diameter in zip(diameter_labels, diameters):
                    curve = build_open_water_polynomial(
                        propeller_geometry,
                        coefficients=coefficients,
                        diameter_m=diameter,
                        apply_full_scale_correction=True,
                    )
                    station = PropellerStation(
                        station_id="P1",
                        x_over_lpp=0.0,
                        y_over_lpp=0.0,
                        diameter_m=diameter,
                    )
                    for speed_label, speed_kn in zip(speed_labels, speeds_kn):
                        speed_mps = speed_kn * KNOT_TO_MPS
                        for wake_label, wake in zip(wake_labels, wake_values):
                            for rpm in shaft_rpm_sweep:
                                operating_point = PropellerOperatingPoint(
                                    station=station,
                                    shaft_rps=float(rpm) / 60.0,
                                    ship_surge_mps=speed_mps,
                                    wake_fraction=wake,
                                    thrust_deduction=0.0,
                                )
                                load = evaluate_propeller_load(
                                    operating_point,
                                    curve,
                                    water_density_kg_m3=geometry["water_density_kg_m3"],
                                    lpp_m=geometry["lpp_m"],
                                )
                                kt = load.thrust_coefficient
                                kq = load.torque_coefficient
                                eta0 = (
                                    load.advance_ratio * kt / (2.0 * np.pi * kq)
                                    if kt > 0.0 and kq > 0.0
                                    else None
                                )
                                loaded = kt > 0.0 and kq > 0.0
                                if loaded:
                                    loaded_count += 1
                                shaft_power_kw = load.shaft_power_w / 1000.0
                                power_band = (
                                    "below_observed_reference_band"
                                    if shaft_power_kw < power_min
                                    else "within_observed_reference_band"
                                    if shaft_power_kw <= power_max
                                    else "above_observed_reference_band"
                                )
                                row = {
                                    "propeller_scenario_id": (
                                        f"B{blade_count}_EAR{ear:.2f}_PD{pd:.2f}"
                                    ),
                                    "blade_count": blade_count,
                                    "expanded_area_ratio": ear,
                                    "pitch_diameter_ratio": pd,
                                    "diameter_case": diameter_label,
                                    "diameter_m": diameter,
                                    "speed_case": speed_label,
                                    "speed_kn": speed_kn,
                                    "wake_case": wake_label,
                                    "wake_fraction": wake,
                                    "shaft_rpm": rpm,
                                    "advance_ratio_J": load.advance_ratio,
                                    "KT_full_scale": kt,
                                    "KQ_full_scale": kq,
                                    "open_water_efficiency": eta0,
                                    "gross_open_water_thrust_kN": load.thrust_n / 1000.0,
                                    "torque_kNm": load.torque_nm / 1000.0,
                                    "shaft_power_kW": shaft_power_kw,
                                    "loaded_ahead_condition": loaded,
                                    "thrust_deduction_applied": False,
                                    "comparison_to_observed_installed_power_band": power_band,
                                }
                                rows.append(row)
                                advance_values.append(load.advance_ratio)
                                thrust_values.append(load.thrust_n / 1000.0)
                                power_values.append(shaft_power_kw)

    reference_id = "B4_EAR0.70_PD1.00"
    reference_rows = [
        row
        for row in rows
        if row["propeller_scenario_id"] == reference_id
        and row["diameter_case"] == "empirical_central"
        and row["speed_case"] == "nominal_reference"
        and row["wake_case"] == "median"
    ]
    report = {
        "schema_version": 1,
        "status": "conditional_single_screw_single_rudder_open_water_load_map",
        "target_geometry": geometry,
        "source_empirical_prior": {
            "source_dataset": "Yoshimura_2025_S1_S20_public_subset",
            "propeller_diameter_prior_m": {
                "minimum": diameters[0],
                "central": diameters[1],
                "maximum": diameters[2],
            },
            "propeller_wake_fraction_prior": wake_cases,
            "speed_reference_kn": list(speeds_kn),
            "installed_power_reference_kW": [power_min, power_max],
        },
        "sweep_assumptions": {
            "shaft_rpm": list(shaft_rpm_sweep),
            "shaft_rpm_status": "engineering_sensitivity_sweep_not_reported_target_or_reference_rpm",
            "propeller_family": "Wageningen_B_series",
            "candidate_geometry_count": candidate_count,
            "diameter_cases": list(diameter_labels),
            "speed_cases": list(speed_labels),
            "wake_cases": list(wake_labels),
            "full_scale_correction": "ITTC_1978_section_drag_kp_30_micrometre",
            "thrust_deduction_applied": False,
            "hull_resistance_model_included": False,
            "required_ship_thrust_solved": False,
        },
        "operating_map_summary": {
            "point_count": len(rows),
            "advance_ratio_J": _quantile_summary(advance_values),
            "gross_open_water_thrust_kN": _quantile_summary(thrust_values),
            "shaft_power_kW": _quantile_summary(power_values),
            "loaded_ahead_points": loaded_count,
            "loaded_ahead_fraction": loaded_count / len(rows),
        },
        "illustrative_reference_case_not_selected": {
            "propeller_scenario_id": reference_id,
            "diameter_case": "empirical_central",
            "speed_case": "nominal_reference",
            "wake_case": "median",
            "operating_points_by_shaft_rpm": reference_rows,
        },
        "limitations": [
            "The 8.8-10.0 kn and 300-331 kW values are observed references for nearby 993-1046 DWT ships, not target-vessel requirements.",
            "The empirical Dp/d and wake priors are conditional on single-propeller/single-rudder deep-water cases.",
            "RPM values are an engineering sweep; no target or reference shaft RPM is reported in the selected JICA tables.",
            "Open-water gross thrust is reported with zero thrust deduction; hull/propeller interaction and required ship thrust are not solved.",
            "The installed engine-power reference is not directly interchangeable with propeller shaft power because drivetrain losses and engine rating conditions are not modelled.",
            "No propeller, shaft count, rudder arrangement or propulsion architecture is selected.",
            "No shallow-water, bank, cavitation, ventilation or propeller-hull clearance analysis is included.",
        ],
        "decisions": {
            "propeller_geometry_selected": False,
            "propulsion_architecture_selected": False,
            "target_vessel_parameter_file_updated": False,
            "target_vessel_physical_validation_claimed": False,
        },
    }
    return report, rows


def write_rows(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError("operating map is empty")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--csv-out", type=Path, default=DEFAULT_PROPULSION_ENVELOPE)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    try:
        geometry, dataset, prior, operating = load_target_inputs(
            args.design_basis,
            args.dataset,
        )
        report, rows = build_operating_map(
            geometry,
            dataset,
            prior,
            operating,
        )
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))

    write_rows(args.csv_out, rows)
    report["source_design_basis"] = str(args.design_basis)
    report["source_empirical_dataset"] = str(args.dataset)
    report["operating_map_csv"] = str(args.csv_out)
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
