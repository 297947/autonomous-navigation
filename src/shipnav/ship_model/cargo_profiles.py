"""Reusable conditional cargo model builder (existing empirical procedure).

The case remains a conditional single-screw engineering scenario, not an
identified or physically validated target vessel.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from statistics import median
from typing import Any, Literal

import numpy as np

from shipnav.schemas.navigation import ShipState
from shipnav.schemas.vessel import VesselGeometry
from shipnav.ship_model.cargo_design import CargoDesign, CargoHardware
from shipnav.ship_model.holtrop_mennen_1984 import (
    build_holtrop_mennen_resistance_envelope,
    build_mmg_resistance_curve,
    estimate_holtrop_mennen_1984,
)
from shipnav.ship_model.mmg_empirical_prior import load_public_mmg_prior_dataset
from shipnav.ship_model.mmg_prior_ensemble import generate_target_mmg_prior_ensemble
from shipnav.ship_model.mmg_rudder import RudderGeometry, RudderInteractionParameters
from shipnav.ship_model.mmg_shallow_water import (
    VALIDATED_H_OVER_T_RANGE,
    build_mmg_shallow_water_resistance_curve,
    estimate_shallow_water_resistance,
)
from shipnav.ship_model.mmg_single_screw import (
    MMGSingleScrewSingleRudderModel,
    PropellerWakeLaw,
    ResistanceCoefficientCurve,
    SingleRudderConfiguration,
    SingleScrewPropellerConfiguration,
)
from shipnav.ship_model.mmg_yoshimura_regression import estimate_yoshimura_2025_published_regression
from shipnav.ship_model.propeller_powering import (
    solve_single_screw_propeller_operating_point,
    solve_single_screw_speed_at_fixed_shaft_rate,
)
from shipnav.ship_model.propulsion_layout import PropellerStation
from shipnav.ship_model.target_holtrop_scenarios import (
    SPEED_GRID_MPS,
    build_target_scenarios,
    derive_density_loading_condition,
    load_target_geometry,
)
from shipnav.ship_model.vessel_profile import HydrostaticCondition, SingleScrewSpec, VesselProfile
from shipnav.ship_model.wageningen_b_series import (
    WageningenBSeriesGeometry,
    build_open_water_polynomial,
    load_wageningen_b_series_coefficients,
)

NOMINAL_SPEED_MPS = 4.5
RESISTANCE_SPEED_GRID_MPS = (
    0.5,
    1.0,
    1.5,
    2.0,
    2.5,
    3.0,
    3.5,
    4.0,
    4.5,
    5.0,
    5.5,
    6.0,
    6.5,
    7.0,
)
PROP_X_OVER_LPP = -0.47
RUDDER_X_OVER_LPP = -0.50
RUDDER_AREA_REFERENCE_RATIO = 5.0 / (56.85 * 3.14)
RUDDER_ASPECT_RATIO_ASSUMPTION = 1.5
RUDDER_RATE_DEG_S_REFERENCE = 2.5
RUDDER_MAX_DEG = 35.0
YBetaSource = Literal["knn_s1_s20", "yoshimura_2025_formula"]
OperatingMode = Literal["constant_speed", "fixed_deep_water_rpm"]
BLADE_COUNT = 4
EXPANDED_AREA_RATIO = 0.673
PITCH_DIAMETER_RATIO = 0.942
RELATIVE_ROTATIVE_EFFICIENCY = 0.99
SHAFT_EFFICIENCY = 0.99


def _target_thrust_deduction(
    geometry: dict[str, float],
    midship_coefficient: float,
    propeller_diameter_m: float,
) -> dict[str, float]:
    cb = geometry["Cb"]
    cp = cb / midship_coefficient
    length = geometry["Lpp_m"]
    breadth = geometry["B_m"]
    draft = geometry["draft_m"]
    diameter = propeller_diameter_m
    values = {
        "Heckscher_single_screw_cargo": 0.5 * cp - 0.12,
        "Danckwardt_single_screw_cargo": 0.5 * cb - 0.15,
        "Holtrop_Mennen_1982_single_screw": (
            0.001979 * length / (breadth * (1.0 - cp))
            + 1.0585 * breadth / length
            - 0.00524
            - 0.1418 * diameter**2 / (breadth * draft)
        ),
    }
    for name, value in values.items():
        if not 0.0 <= value < 1.0:
            raise ValueError(f"{name} produced nonphysical t_P={value:.6g}")
    return values


def _median_resistance_parameters(geometry: dict[str, float]):
    scenarios = build_target_scenarios(geometry)
    envelope = build_holtrop_mennen_resistance_envelope(SPEED_GRID_MPS, scenarios)
    scored = []
    for record in envelope["scenarios"]:
        mean_resistance = float(
            np.mean([point["resistance_total_n"] for point in record["resistance_curve"]])
        )
        scored.append((mean_resistance, record))
    scored.sort(key=lambda item: item[0])
    selected = scored[len(scored) // 2][1]
    scenario_index = int(selected["scenario_id"].rsplit("_", 1)[1])
    return scenarios[scenario_index], selected


def build_conditional_model(
    sample: dict[str, Any],
    geometry: dict[str, float],
    resistance_curve: ResistanceCoefficientCurve,
    resistance_parameters: Any,
    coefficient_set: Any,
    y_beta_source: YBetaSource = "knn_s1_s20",
    hardware_reference_geometry: dict[str, float] | None = None,
    h_over_t: float | None = None,
    operating_mode: OperatingMode = "constant_speed",
    *,
    hardware: CargoHardware | None = None,
    speed_mps: float = NOMINAL_SPEED_MPS,
) -> tuple[MMGSingleScrewSingleRudderModel, dict[str, Any]]:
    """Build one single-screw/FPP candidate with an explicit Y_beta model form."""
    hardware_geometry = hardware_reference_geometry or geometry
    if hardware is not None:
        propeller_diameter = hardware.diameter_m
        propeller_geometry = hardware.propeller
    else:
        propeller_diameter = (
            float(sample["auxiliary_geometry_ratios"]["D_p_over_d"])
            * float(hardware_geometry["draft_m"])
        )
        propeller_geometry = WageningenBSeriesGeometry(
            blade_count=BLADE_COUNT,
            pitch_diameter_ratio=PITCH_DIAMETER_RATIO,
            expanded_area_ratio=EXPANDED_AREA_RATIO,
        )
    open_water_curve = build_open_water_polynomial(
        propeller_geometry,
        coefficients=coefficient_set,
        diameter_m=propeller_diameter,
        apply_full_scale_correction=True,
    )

    interactions = sample["single_screw_single_rudder_interaction"]
    wake = PropellerWakeLaw.from_prior_sample(sample)
    thrust_deduction_scenarios = _target_thrust_deduction(
        geometry,
        midship_coefficient=float(resistance_parameters.midship_coefficient),
        propeller_diameter_m=propeller_diameter,
    )
    selected_t_p = float(median(thrust_deduction_scenarios.values()))

    deep_water_point = estimate_holtrop_mennen_1984(
        speed_mps,
        resistance_parameters,
    )
    shallow_water_point = (
        estimate_shallow_water_resistance(
            speed_mps,
            resistance_parameters,
            h_over_t,
        )
        if h_over_t is not None
        else None
    )
    if operating_mode not in ("constant_speed", "fixed_deep_water_rpm"):
        raise ValueError("unsupported operating_mode")
    deep_water_powering = solve_single_screw_propeller_operating_point(
        ship_speed_mps=speed_mps,
        resistance_total_n=deep_water_point.resistance_total_n,
        propeller_diameter_m=propeller_diameter,
        water_density_kg_m3=geometry["water_density_kg_m3"],
        wake_fraction=wake.w_p0,
        thrust_deduction=selected_t_p,
        open_water_curve=open_water_curve,
        relative_rotative_efficiency=RELATIVE_ROTATIVE_EFFICIENCY,
        shaft_efficiency=SHAFT_EFFICIENCY,
    )
    shallow_operating_resistance = (
        shallow_water_point.shallow_water_resistance_n
        if shallow_water_point is not None
        else deep_water_point.resistance_total_n
    )
    constant_speed_powering = solve_single_screw_propeller_operating_point(
        ship_speed_mps=speed_mps,
        resistance_total_n=shallow_operating_resistance,
        propeller_diameter_m=propeller_diameter,
        water_density_kg_m3=geometry["water_density_kg_m3"],
        wake_fraction=wake.w_p0,
        thrust_deduction=selected_t_p,
        open_water_curve=open_water_curve,
        relative_rotative_efficiency=RELATIVE_ROTATIVE_EFFICIENCY,
        shaft_efficiency=SHAFT_EFFICIENCY,
    )
    if (
        deep_water_powering.status != "solved"
        or deep_water_powering.shaft_rate_rps is None
    ):
        raise ValueError(
            f"deep-water propeller operating point failed: {deep_water_powering.reason}"
        )
    if (
        constant_speed_powering.status != "solved"
        or constant_speed_powering.shaft_rate_rps is None
    ):
        raise ValueError(
            "constant-speed propeller operating point failed: "
            f"{constant_speed_powering.reason}"
        )

    fixed_rpm_equilibrium = None
    if operating_mode == "constant_speed":
        operating_speed_mps = speed_mps
        operating_shaft_rate_rps = constant_speed_powering.shaft_rate_rps
        operating_shaft_power_w = constant_speed_powering.shaft_power_w
        operating_powering = constant_speed_powering
    elif shallow_water_point is None:
        operating_speed_mps = speed_mps
        operating_shaft_rate_rps = deep_water_powering.shaft_rate_rps
        operating_shaft_power_w = deep_water_powering.shaft_power_w
        operating_powering = deep_water_powering
    else:
        # The inverse powering solver requires dimensional resistance in N.
        # ResistanceCoefficientCurve.evaluate() returns dimensionless R0', which
        # is used by the MMG force model and must not be passed into this balance.
        def dimensional_shallow_resistance(speed_mps: float) -> float:
            # Convert the interpolated dimensionless MMG R0' value back to N
            # with the exact force scale used by MMGSingleScrewSingleRudderModel.
            # This keeps the powering root and the initialized MMG surge balance
            # on the same resistance curve (rather than mixing interpolation
            # with a separately re-evaluated Holtrop value).
            force_scale = (
                0.5
                * geometry["water_density_kg_m3"]
                * geometry["Lpp_m"]
                * geometry["draft_m"]
                * speed_mps**2
            )
            return resistance_curve.evaluate(speed_mps) * force_scale

        fixed_rpm_equilibrium = solve_single_screw_speed_at_fixed_shaft_rate(
            shaft_rate_rps=deep_water_powering.shaft_rate_rps,
            resistance_function=dimensional_shallow_resistance,
            propeller_diameter_m=propeller_diameter,
            water_density_kg_m3=geometry["water_density_kg_m3"],
            wake_fraction=wake.w_p0,
            thrust_deduction=selected_t_p,
            open_water_curve=open_water_curve,
            speed_min_mps=resistance_curve.speed_mps[0],
            speed_max_mps=resistance_curve.speed_mps[-1],
            relative_rotative_efficiency=RELATIVE_ROTATIVE_EFFICIENCY,
            shaft_efficiency=SHAFT_EFFICIENCY,
        )
        if fixed_rpm_equilibrium.status != "solved":
            raise ValueError(
                "fixed deep-water RPM has no shallow-water equilibrium: "
                f"{fixed_rpm_equilibrium.reason}"
            )
        operating_speed_mps = fixed_rpm_equilibrium.ship_speed_mps
        operating_shaft_rate_rps = deep_water_powering.shaft_rate_rps
        operating_shaft_power_w = fixed_rpm_equilibrium.shaft_power_w
        operating_powering = fixed_rpm_equilibrium
    if hardware is not None:
        rudder_area, rudder_height = hardware.rudder_area_m2, hardware.rudder_height_m
    else:
        # The reference area ratio is a scenario assumption for legacy inputs.
        rudder_area = RUDDER_AREA_REFERENCE_RATIO * geometry["Lpp_m"] * hardware_geometry["draft_m"]
        rudder_height = math.sqrt(RUDDER_ASPECT_RATIO_ASSUMPTION * rudder_area)
    propeller_station = PropellerStation(
        station_id="conditional_FPP_P1",
        x_over_lpp=PROP_X_OVER_LPP,
        y_over_lpp=0.0,
        diameter_m=propeller_diameter,
    )
    propeller = SingleScrewPropellerConfiguration(
        station=propeller_station,
        open_water_curve=open_water_curve,
        wake_law=wake,
        thrust_deduction=selected_t_p,
    )
    rudder = SingleRudderConfiguration(
        geometry=RudderGeometry(
            rudder_id="conditional_conventional_R1",
            area_m2=rudder_area,
            height_m=rudder_height,
            x_r_over_lpp=RUDDER_X_OVER_LPP,
        ),
        interaction=RudderInteractionParameters(
            one_minus_t_r=float(interactions["one_minus_t_R"]),
            a_h=float(interactions["a_H"]),
            x_h_over_lpp=float(interactions["x_H_over_L"]),
            epsilon=float(interactions["epsilon"]),
            kappa=float(interactions["k_x"]),
            gamma_r_plus=float(interactions["gamma_R_plus"]),
            gamma_r_minus=float(interactions["gamma_R_minus"]),
            l_r_over_lpp=float(interactions["l_R_over_L"]),
            eta=propeller_diameter / rudder_height,
        ),
    )
    if y_beta_source not in ("knn_s1_s20", "yoshimura_2025_formula"):
        raise ValueError("unsupported Y_beta model-form source")
    model_sample = sample
    formula_y_beta = None
    if y_beta_source == "yoshimura_2025_formula":
        formula_prior = estimate_yoshimura_2025_published_regression(
            lpp_m=geometry["Lpp_m"],
            breadth_m=geometry["B_m"],
            draft_m=geometry["draft_m"],
            block_coefficient=geometry["Cb"],
            vessel_category="merchant",
            trim_over_mean_draft=0.0,
            one_minus_w_p=1.0 - wake.w_p0,
        )
        formula_y_beta = float(
            formula_prior["project_enu_linear_coefficients"]["Y_beta"]
        )
        model_sample = dict(sample)
        model_sample["raw_hull_derivatives_project_enu_beta_basis"] = dict(
            sample["raw_hull_derivatives_project_enu_beta_basis"]
        )
        model_sample["raw_hull_derivatives_project_enu_beta_basis"][
            "Y_beta"
        ] = formula_y_beta
    model = MMGSingleScrewSingleRudderModel.from_prior_sample(
        model_sample,
        resistance_curve=resistance_curve,
        propeller=propeller,
        rudder=rudder,
        lateral_basis="beta",
    )
    initial_state = ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.0,
        surge_mps=operating_speed_mps,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )
    initial_forces = model.force_breakdown(
        initial_state,
        rudder_angle_port_rad=0.0,
        propeller_rps=operating_shaft_rate_rps,
    )
    metadata = {
        "sample_id": sample["sample_id"],
        "source_case_id": sample["source_case_id"],
        "hull_model_form": {
            "Y_beta_source": y_beta_source,
            "Y_beta_used_project_enu": model.hull_derivatives.y_beta,
            "Y_beta_knn_sample": sample[
                "raw_hull_derivatives_project_enu_beta_basis"
            ]["Y_beta"],
            "Y_beta_2025_formula": formula_y_beta,
            "scope": "Y_beta_only_model_form_branch; all other sample parameters held fixed",
        },
        "source_case_weight": sample["source_case_weight"],
        "propeller": {
            "diameter_m": propeller_diameter,
            "x_over_lpp": PROP_X_OVER_LPP,
            "blade_count": propeller_geometry.blade_count,
            "expanded_area_ratio": propeller_geometry.expanded_area_ratio,
            "pitch_diameter_ratio": propeller_geometry.pitch_diameter_ratio,
            "wake_fraction": wake.w_p0,
            "thrust_deduction_t_P": selected_t_p,
            "thrust_deduction_scenarios": thrust_deduction_scenarios,
            "nominal_shaft_rate_rps": operating_shaft_rate_rps,
            "nominal_shaft_rate_rpm": 60.0 * operating_shaft_rate_rps,
            "nominal_shaft_power_w": operating_shaft_power_w,
            "nominal_open_water_efficiency": operating_powering.open_water_efficiency,
            "operating_mode": operating_mode,
            "nominal_speed_mps": speed_mps,
            "operating_speed_mps": operating_speed_mps,
            "deep_water_shaft_rate_rpm": deep_water_powering.shaft_rate_rpm,
            "deep_water_shaft_power_w": deep_water_powering.shaft_power_w,
            "fixed_rpm_equilibrium": (
                fixed_rpm_equilibrium.__dict__
                if fixed_rpm_equilibrium is not None
                else None
            ),
            "open_water_curve_id": open_water_curve.curve_id,
        },
        "rudder": {
            "area_m2": rudder_area,
            "height_m": rudder_height,
            "aspect_ratio_assumption": RUDDER_ASPECT_RATIO_ASSUMPTION,
            "area_ratio_source": "N7_table1_scaled_by_Lpp_times_draft",
            "x_over_lpp": RUDDER_X_OVER_LPP,
            "rate_deg_s": RUDDER_RATE_DEG_S_REFERENCE,
            "max_angle_deg": RUDDER_MAX_DEG,
            "eta_Dp_over_H": propeller_diameter / rudder_height,
        },
        "nominal_straight_ahead_force_balance": {
            "hull_force_x_n": initial_forces.hull_wrench.force_x_n,
            "propeller_force_x_n": initial_forces.propeller_wrench.force_x_n,
            "rudder_force_x_n": initial_forces.rudder_load.body_wrench.force_x_n,
            "total_force_x_n": initial_forces.total_wrench.force_x_n,
            "hull_force_y_n": initial_forces.hull_wrench.force_y_n,
            "propeller_force_y_n": initial_forces.propeller_wrench.force_y_n,
            "rudder_force_y_n": initial_forces.rudder_load.body_wrench.force_y_n,
            "total_force_y_n": initial_forces.total_wrench.force_y_n,
            "total_yaw_moment_nm": initial_forces.total_wrench.yaw_moment_nm,
        },
        "resistance_scenario_id": "median_Holtrop_Mennen_108_case",
        "resistance_midship_coefficient": resistance_parameters.midship_coefficient,
        "resistance_model": (
            "Holtrop_Mennen_1984_plus_Millward_viscous_increment"
            if shallow_water_point is not None
            else "Holtrop_Mennen_1984_deep_water"
        ),
        "h_over_t": h_over_t,
        "water_depth_m": (
            shallow_water_point.water_depth_m
            if shallow_water_point is not None
            else None
        ),
        "deep_water_resistance_n": deep_water_point.resistance_total_n,
        "operating_resistance_n": (
            estimate_shallow_water_resistance(
                operating_speed_mps,
                resistance_parameters,
                h_over_t,
            ).shallow_water_resistance_n
            if h_over_t is not None
            else estimate_holtrop_mennen_1984(
                operating_speed_mps,
                resistance_parameters,
            ).resistance_total_n
        ),
        "operating_speed_mps": operating_speed_mps,
        "additional_shallow_resistance_n": (
            estimate_shallow_water_resistance(
                operating_speed_mps,
                resistance_parameters,
                h_over_t,
            ).additional_shallow_resistance_n
            if shallow_water_point is not None
            else 0.0
        ),
        "millward_dk": (
            shallow_water_point.millward_dk
            if shallow_water_point is not None
            else 0.0
        ),
        "nominal_speed_power_balance_mode": operating_mode,
    }
    if hardware is not None:
        metadata["rudder"].update(
            aspect_ratio_assumption=rudder_height**2/rudder_area,
            area_ratio_source=hardware.source_reference,
            rate_deg_s=hardware.rudder_rate_deg_s, max_angle_deg=hardware.rudder_max_deg,
        )
        metadata["propeller"]["hardware_source"] = hardware.source_reference
    return model, metadata


@dataclass(frozen=True)
class PreparedCargoProfile:
    profile: VesselProfile
    operating_report: dict[str, Any]


def prepare_cargo_profile(
    *,
    profile_id: str,
    design_basis: Path | CargoDesign,
    dataset_path: Path,
    propeller_coefficient_path: Path,
    random_seed: int,
    sample_count: int,
    sample_index: int,
    water_domain: Literal["seawater", "freshwater"],
    y_beta_source: YBetaSource = "knn_s1_s20",
    h_over_t: float | None = None,
    operating_mode: OperatingMode = "constant_speed",
    navigation_geometry: VesselGeometry | None = None,
) -> PreparedCargoProfile:
    """Create a registered-profile-ready case using the existing empirical builder.

    Input paths, seed and draw selection are explicit; no default target or
    hydrodynamic coefficients are copied from the benchmark vessels.
    Any changed hull/loading case must regenerate the dependent model inputs.
    """
    if type(sample_count) is not int or sample_count < 1:
        raise ValueError("sample_count must be a positive integer")
    if type(sample_index) is not int or not 0 <= sample_index < sample_count:
        raise ValueError("sample_index must select one requested draw")
    if h_over_t is not None:
        lower, upper = VALIDATED_H_OVER_T_RANGE
        if not lower <= h_over_t <= upper:
            raise ValueError("h_over_t is outside the published resistance-correction range")
    if water_domain not in ("seawater", "freshwater"):
        raise ValueError("water_domain must be seawater or freshwater")
    design = design_basis if isinstance(design_basis, CargoDesign) else None
    speed = NOMINAL_SPEED_MPS
    vessel_id = "conditional_cargo_design"
    if design is not None:
        if navigation_geometry is not None:
            raise ValueError("explicit design already defines navigation geometry")
        navigation_geometry = g = design.geometry
        vessel_id = g.vessel_id
        source = g.source_reference
        density = 1025.0 if water_domain == "seawater" else 1000.0
        if g.water_density_kg_m3 != density:
            raise ValueError("explicit geometry density must match selected water domain")
        speed = design.speed_mps
        if not RESISTANCE_SPEED_GRID_MPS[0] <= speed <= RESISTANCE_SPEED_GRID_MPS[-1]:
            raise ValueError("speed outside resistance grid")
        reference = geometry = {
            "Lpp_m": g.length_between_perpendiculars_m, "B_m": g.hydrostatic_beam_m,
            "draft_m": g.draft_m, "displacement_mass_kg": g.displacement_mass_kg,
            "water_density_kg_m3": density, "displacement_volume_m3": g.displacement_volume_m3,
            "Cb": g.implied_block_coefficient,
        }
    else:
        source = str(design_basis)
        reference = load_target_geometry(design_basis)
        geometry = (reference if water_domain == "seawater"
                    else derive_density_loading_condition(reference, 1000.0))
    loading = HydrostaticCondition(
        geometry["Lpp_m"], geometry["B_m"], geometry["draft_m"],
        geometry["displacement_mass_kg"], geometry["water_density_kg_m3"],
    )
    dataset = load_public_mmg_prior_dataset(dataset_path)
    ensemble = generate_target_mmg_prior_ensemble(
        dataset,
        dict(lpp_m=loading.lpp_m, breadth_m=loading.hydrostatic_beam_m,
             draft_m=loading.draft_m, displacement_mass_kg=loading.displacement_mass_kg,
             water_density_kg_m3=loading.water_density_kg_m3),
        sample_count=sample_count, random_seed=random_seed,
    )
    sample = ensemble["samples"][sample_index]
    resistance_parameters, selection = _median_resistance_parameters(geometry)
    # Include the requested operating point exactly in the MMG interpolation grid.
    grid = tuple(sorted(set(RESISTANCE_SPEED_GRID_MPS) | {speed}))
    curve = (
        build_mmg_resistance_curve(grid, resistance_parameters)
        if h_over_t is None else build_mmg_shallow_water_resistance_curve(
            grid, resistance_parameters, h_over_t
        )
    )
    model, metadata = build_conditional_model(
        sample, geometry, curve, resistance_parameters,
        load_wageningen_b_series_coefficients(propeller_coefficient_path),
        y_beta_source=y_beta_source, hardware_reference_geometry=reference,
        h_over_t=h_over_t, operating_mode=operating_mode,
        hardware=design.hardware if design else None, speed_mps=speed,
    )
    metadata["profile_preparation"] = {
        "design_basis": source,
        "dataset_path": str(dataset_path),
        "propeller_coefficient_path": str(propeller_coefficient_path),
        "random_seed": random_seed, "sample_count": sample_count,
        "sample_index": sample_index, "water_domain": water_domain,
        "resistance_selection": selection["scenario_id"],
    }
    if design:
        metadata["profile_preparation"]["explicit_design"] = design.model_dump()
    sources = (source, design.hardware.source_reference) if design else (source,)
    profile = VesselProfile(
        profile_id=profile_id, vessel_id=vessel_id,
        scale_basis="design_scenario", evidence_status="empirical_scenario",
        source_references=(
            *sources,
            str(dataset_path), str(propeller_coefficient_path),
            f"prior seed={random_seed}; count={sample_count}; index={sample_index}; "
            f"sample={metadata['sample_id']}; case={metadata['source_case_id']}",
            f"resistance={selection['scenario_id']}; Y_beta={y_beta_source}; "
            f"water_domain={water_domain}; operating_mode={operating_mode}",
        ),
        limitations=(
            "conditional single fixed-pitch propeller and single rudder",
            "empirical, not identified/physically validated target",
            "no engine torque/RPM limit, bank, squat or shallow-water sway/yaw corrections",
            "precomputed depth-specific resistance only; no online depth response",
            "rudder metadata is scenario assumption, not enforced by dynamics step",
            "reported source length is not a verified enclosing hull LOA",
        ),
        backend=SingleScrewSpec.from_model(model), loading=loading,
        navigation_geometry=navigation_geometry,
        nominal_speed_mps=metadata["propeller"]["operating_speed_mps"],
        nominal_shaft_rate_rps=metadata["propeller"]["nominal_shaft_rate_rps"],
        rudder_max_deg=metadata["rudder"]["max_angle_deg"],
        rudder_rate_deg_s=metadata["rudder"]["rate_deg_s"],
        resistance_h_over_t=h_over_t,
    )
    return PreparedCargoProfile(profile, metadata)
