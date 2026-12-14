"""Run a conditional single-screw/single-rudder MMG sensitivity ensemble.

This is an engineering scenario study, not a target-vessel identification or
physical validation. Every uncertain or cross-referenced input is recorded.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from statistics import median
from typing import Any, Literal

import numpy as np
import yaml

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.holtrop_mennen_1984 import (
    build_holtrop_mennen_resistance_envelope,
    build_mmg_resistance_curve,
    estimate_holtrop_mennen_1984,
)
from shipnav.ship_model.mmg_empirical_prior import (
    DEFAULT_DATASET,
    load_public_mmg_prior_dataset,
)
from shipnav.ship_model.mmg_prior_ensemble import generate_target_mmg_prior_ensemble
from shipnav.ship_model.mmg_rudder import (
    RudderGeometry,
    RudderInteractionParameters,
)
from shipnav.ship_model.mmg_shallow_water import (
    VALIDATED_H_OVER_T_RANGE,
    build_mmg_shallow_water_resistance_curve,
    estimate_shallow_water_resistance,
    millward_additional_form_factor,
)
from shipnav.ship_model.mmg_single_screw import (
    MMGSingleScrewSingleRudderModel,
    PropellerWakeLaw,
    ResistanceCoefficientCurve,
    SingleRudderConfiguration,
    SingleScrewPropellerConfiguration,
)
from shipnav.ship_model.mmg_yoshimura_regression import (
    estimate_yoshimura_2025_published_regression,
)
from shipnav.ship_model.propeller_powering import (
    solve_single_screw_propeller_operating_point,
    solve_single_screw_speed_at_fixed_shaft_rate,
)
from shipnav.ship_model.propulsion_layout import PropellerStation
from shipnav.ship_model.target_holtrop_scenarios import (
    DEFAULT_DESIGN_BASIS,
    SPEED_GRID_MPS,
    build_target_scenarios,
    derive_density_loading_condition,
    load_target_geometry,
)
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


class RateLimitedRudder:
    """Simple angle/rate actuator wrapper; input and output are port-positive."""

    def __init__(
        self,
        rate_deg_s: float = RUDDER_RATE_DEG_S_REFERENCE,
        max_angle_deg: float = RUDDER_MAX_DEG,
    ) -> None:
        if rate_deg_s <= 0.0 or max_angle_deg <= 0.0:
            raise ValueError("rudder rate and angle limits must be positive")
        self.max_rate_rad_s = math.radians(rate_deg_s)
        self.max_angle_rad = math.radians(max_angle_deg)
        self.angle_rad = 0.0

    def step(self, command_rad: float, dt_s: float) -> float:
        target = max(-self.max_angle_rad, min(self.max_angle_rad, command_rad))
        max_delta = self.max_rate_rad_s * dt_s
        delta = max(-max_delta, min(max_delta, target - self.angle_rad))
        self.angle_rad += delta
        return self.angle_rad


def _finite_state(state: ShipState) -> bool:
    values = (
        state.x_m,
        state.y_m,
        state.heading_rad,
        state.surge_mps,
        state.sway_mps,
        state.yaw_rate_radps,
    )
    return all(math.isfinite(value) for value in values) and (
        math.hypot(state.surge_mps, state.sway_mps) >= 0.45
    )


def _unwrap_heading(current: float, previous: float, unwrapped: float) -> float:
    delta = math.atan2(math.sin(current - previous), math.cos(current - previous))
    return unwrapped + delta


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
) -> tuple[MMGSingleScrewSingleRudderModel, dict[str, Any]]:
    """Build one single-screw/FPP candidate with an explicit Y_beta model form."""
    hardware_geometry = hardware_reference_geometry or geometry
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
        NOMINAL_SPEED_MPS,
        resistance_parameters,
    )
    shallow_water_point = (
        estimate_shallow_water_resistance(
            NOMINAL_SPEED_MPS,
            resistance_parameters,
            h_over_t,
        )
        if h_over_t is not None
        else None
    )
    if operating_mode not in ("constant_speed", "fixed_deep_water_rpm"):
        raise ValueError("unsupported operating_mode")
    deep_water_powering = solve_single_screw_propeller_operating_point(
        ship_speed_mps=NOMINAL_SPEED_MPS,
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
        ship_speed_mps=NOMINAL_SPEED_MPS,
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
        operating_speed_mps = NOMINAL_SPEED_MPS
        operating_shaft_rate_rps = constant_speed_powering.shaft_rate_rps
        operating_shaft_power_w = constant_speed_powering.shaft_power_w
        operating_powering = constant_speed_powering
    elif shallow_water_point is None:
        operating_speed_mps = NOMINAL_SPEED_MPS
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
                * geometry["lpp_m"]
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
    operating_resistance = resistance_curve.evaluate(operating_speed_mps)

    # Scale the published N7 rudder area ratio to the provisional target geometry.
    # N7 is a research-vessel cross-reference; this is not target rudder data.
    rudder_area = (
        RUDDER_AREA_REFERENCE_RATIO
        * geometry["Lpp_m"]
        * hardware_geometry["draft_m"]
    )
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
            "blade_count": BLADE_COUNT,
            "expanded_area_ratio": EXPANDED_AREA_RATIO,
            "pitch_diameter_ratio": PITCH_DIAMETER_RATIO,
            "wake_fraction": wake.w_p0,
            "thrust_deduction_t_P": selected_t_p,
            "thrust_deduction_scenarios": thrust_deduction_scenarios,
            "nominal_shaft_rate_rps": operating_shaft_rate_rps,
            "nominal_shaft_rate_rpm": 60.0 * operating_shaft_rate_rps,
            "nominal_shaft_power_w": operating_shaft_power_w,
            "nominal_open_water_efficiency": operating_powering.open_water_efficiency,
            "operating_mode": operating_mode,
            "nominal_speed_mps": NOMINAL_SPEED_MPS,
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
        "operating_speed_mps": operating_speed_mps,
    }
    return model, metadata


def simulate_turning_circle(
    model: MMGSingleScrewSingleRudderModel,
    shaft_rps: float,
    direction: str,
    dt_s: float,
    duration_s: float,
    initial_speed_mps: float = NOMINAL_SPEED_MPS,
) -> dict[str, Any]:
    if direction not in ("starboard", "port"):
        raise ValueError("direction must be starboard or port")
    sign = -1.0 if direction == "starboard" else 1.0
    state = ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.0,
        surge_mps=initial_speed_mps,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )
    actuator = RateLimitedRudder()
    command = sign * math.radians(35.0)
    previous_heading = state.heading_rad
    unwrapped_heading = 0.0
    previous_directed_heading = 0.0
    previous_position = (state.x_m, state.y_m)
    advance = None
    tactical_diameter = None
    yaw_rates: list[float] = []
    speeds: list[float] = []

    for index in range(int(round(duration_s / dt_s))):
        actual_rudder = actuator.step(command, dt_s)
        try:
            state = model.step(state, actual_rudder, shaft_rps, dt_s)
        except (ArithmeticError, FloatingPointError, OverflowError, ValueError) as exc:
            return {
                "status": "diverged",
                "direction": direction,
                "time_s": (index + 1) * dt_s,
                "reason": str(exc),
            }
        if not _finite_state(state):
            return {
                "status": "diverged",
                "direction": direction,
                "time_s": (index + 1) * dt_s,
                "reason": "non-finite state or resultant speed below 0.45 m/s",
            }

        unwrapped_heading = _unwrap_heading(
            state.heading_rad,
            previous_heading,
            unwrapped_heading,
        )
        previous_heading = state.heading_rad
        directed = sign * unwrapped_heading
        position = (state.x_m, state.y_m)

        if advance is None and previous_directed_heading < math.pi / 2 <= directed:
            fraction = (math.pi / 2 - previous_directed_heading) / (
                directed - previous_directed_heading
            )
            advance = previous_position[0] + fraction * (
                position[0] - previous_position[0]
            )
        if (
            tactical_diameter is None
            and previous_directed_heading < math.pi <= directed
        ):
            fraction = (math.pi - previous_directed_heading) / (
                directed - previous_directed_heading
            )
            tactical_diameter = abs(
                previous_position[1]
                + fraction * (position[1] - previous_position[1])
            )

        yaw_rates.append(abs(math.degrees(state.yaw_rate_radps)))
        speeds.append(math.hypot(state.surge_mps, state.sway_mps))
        previous_directed_heading = directed
        previous_position = position

    tail_count = max(1, min(len(speeds), int(round(10.0 / dt_s))))
    tail_mean_yaw = float(np.mean(yaw_rates[-tail_count:]))
    tail_mean_speed = float(np.mean(speeds[-tail_count:]))
    if len(speeds) >= 2 * tail_count:
        previous_start = len(speeds) - 2 * tail_count
        previous_speed = float(np.mean(speeds[previous_start:-tail_count]))
        previous_yaw = float(np.mean(yaw_rates[previous_start:-tail_count]))
        speed_change = abs(tail_mean_speed - previous_speed) / max(
            abs(previous_speed), 1.0e-6
        )
        yaw_change = abs(tail_mean_yaw - previous_yaw) / max(
            abs(previous_yaw), 1.0e-6
        )
        tail_converged = speed_change <= 0.05 and yaw_change <= 0.05
    else:
        speed_change = None
        yaw_change = None
        tail_converged = False
    tail_diameter = (
        2.0 * tail_mean_speed / math.radians(tail_mean_yaw)
        if tail_mean_yaw > 1.0e-6
        else None
    )
    return {
        "status": "completed",
        "direction": direction,
        "rudder_rate_deg_s": RUDDER_RATE_DEG_S_REFERENCE,
        "advance_over_Lpp": (
            advance / model.lpp_m if advance is not None else None
        ),
        "tactical_diameter_over_Lpp": (
            tactical_diameter / model.lpp_m
            if tactical_diameter is not None
            else None
        ),
        "max_yaw_rate_deg_s": max(yaw_rates, default=0.0),
        "tail_mean_yaw_rate_deg_s": tail_mean_yaw,
        "tail_mean_speed_mps": tail_mean_speed,
        "tail_kinematic_diameter_over_Lpp": (
            tail_diameter / model.lpp_m if tail_diameter is not None else None
        ),
        "tail_window_s": 10.0,
        "tail_convergence": {
            "speed_relative_change": speed_change,
            "yaw_rate_relative_change": yaw_change,
            "converged_within_5_percent": tail_converged,
        },
        "final_speed_mps": speeds[-1] if speeds else None,
        "final_heading_unwrapped_deg": math.degrees(unwrapped_heading),
    }


def simulate_zigzag(
    model: MMGSingleScrewSingleRudderModel,
    shaft_rps: float,
    rudder_deg: float,
    dt_s: float,
    duration_s: float,
    initial_speed_mps: float = NOMINAL_SPEED_MPS,
) -> dict[str, Any]:
    rudder_limit = math.radians(rudder_deg)
    direction = -1.0
    state = ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.0,
        surge_mps=initial_speed_mps,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )
    actuator = RateLimitedRudder()
    command = direction * rudder_limit
    previous_heading = state.heading_rad
    unwrapped_heading = 0.0
    previous_directed_yaw = 0.0
    reversal_count = 0
    t_a_prime = None
    first_peak = 0.0
    second_peak = 0.0
    first_osa = None
    second_osa = None

    for index in range(int(round(duration_s / dt_s))):
        actual_rudder = actuator.step(command, dt_s)
        try:
            state = model.step(state, actual_rudder, shaft_rps, dt_s)
        except (ArithmeticError, FloatingPointError, OverflowError, ValueError) as exc:
            return {
                "status": "diverged",
                "time_s": (index + 1) * dt_s,
                "reason": str(exc),
            }
        if not _finite_state(state):
            return {
                "status": "diverged",
                "time_s": (index + 1) * dt_s,
                "reason": "non-finite state or resultant speed below 0.45 m/s",
            }

        unwrapped_heading = _unwrap_heading(
            state.heading_rad,
            previous_heading,
            unwrapped_heading,
        )
        previous_heading = state.heading_rad
        time_s = (index + 1) * dt_s
        directed_heading = direction * unwrapped_heading
        directed_yaw = direction * state.yaw_rate_radps

        if reversal_count == 0 and directed_heading >= rudder_limit:
            t_a_prime = time_s * initial_speed_mps / model.lpp_m
            command = -direction * rudder_limit
            reversal_count = 1
        elif reversal_count == 1:
            first_peak = max(first_peak, directed_heading)
            if (
                previous_directed_yaw > 0.0
                and directed_yaw <= 0.0
                and first_peak > rudder_limit
            ):
                first_osa = math.degrees(first_peak - rudder_limit)
            if directed_heading <= -rudder_limit:
                command = direction * rudder_limit
                reversal_count = 2
        elif reversal_count == 2:
            second_peak = max(second_peak, -directed_heading)
            if (
                previous_directed_yaw < 0.0
                and directed_yaw >= 0.0
                and second_peak > rudder_limit
            ):
                second_osa = math.degrees(second_peak - rudder_limit)
                return {
                    "status": "completed",
                    "rudder_deg": rudder_deg,
                    "rudder_rate_deg_s": RUDDER_RATE_DEG_S_REFERENCE,
                    "t_A_prime": t_a_prime,
                    "first_overshoot_deg": first_osa,
                    "second_overshoot_deg": second_osa,
                    "completed_reversals": reversal_count,
                }
        previous_directed_yaw = directed_yaw

    return {
        "status": "incomplete",
        "rudder_deg": rudder_deg,
        "rudder_rate_deg_s": RUDDER_RATE_DEG_S_REFERENCE,
        "t_A_prime": t_a_prime,
        "first_overshoot_deg": first_osa,
        "second_overshoot_deg": second_osa,
        "completed_reversals": reversal_count,
    }


def _distribution(values: list[float]) -> dict[str, float] | None:
    finite = [float(value) for value in values if math.isfinite(float(value))]
    if not finite:
        return None
    return {
        "minimum": min(finite),
        "q05": float(np.quantile(finite, 0.05)),
        "median": float(np.quantile(finite, 0.50)),
        "q95": float(np.quantile(finite, 0.95)),
        "maximum": max(finite),
    }


def summarize_manoeuvring_records(
    successful: list[dict[str, Any]],
) -> dict[str, Any]:
    """Summarize only metrics actually emitted by each manoeuvre runner."""
    metric_names = {
        "turning_35_starboard": (
            "advance_over_Lpp",
            "tactical_diameter_over_Lpp",
            "max_yaw_rate_deg_s",
            "tail_mean_yaw_rate_deg_s",
            "tail_mean_speed_mps",
            "tail_kinematic_diameter_over_Lpp",
        ),
        "turning_35_port": (
            "advance_over_Lpp",
            "tactical_diameter_over_Lpp",
            "max_yaw_rate_deg_s",
            "tail_mean_yaw_rate_deg_s",
            "tail_mean_speed_mps",
            "tail_kinematic_diameter_over_Lpp",
        ),
        "zigzag_10_10_starboard_first": (
            "t_A_prime",
            "first_overshoot_deg",
            "second_overshoot_deg",
        ),
        "zigzag_20_20_starboard_first": (
            "t_A_prime",
            "first_overshoot_deg",
            "second_overshoot_deg",
        ),
    }
    summaries = {}
    for manoeuvre, metrics in metric_names.items():
        summaries[manoeuvre] = {}
        for metric in metrics:
            values = [
                float(item[manoeuvre][metric])
                for item in successful
                if item[manoeuvre].get("status") == "completed"
                and item[manoeuvre].get(metric) is not None
            ]
            summaries[manoeuvre][metric] = _distribution(values)
    return summaries


def run_sensitivity(
    design_basis: Path,
    dataset_path: Path,
    sample_count: int,
    random_seed: int,
    dt_s: float,
    duration_s: float,
    y_beta_source: YBetaSource = "knn_s1_s20",
    water_domain: Literal["seawater", "freshwater"] = "seawater",
    h_over_t: float | None = None,
    operating_mode: OperatingMode = "constant_speed",
) -> dict[str, Any]:
    reference_geometry = load_target_geometry(design_basis)
    if water_domain == "freshwater":
        basis_geometry = derive_density_loading_condition(
            reference_geometry,
            1000.0,
        )
    elif water_domain == "seawater":
        basis_geometry = reference_geometry
    else:
        raise ValueError("water_domain must be 'seawater' or 'freshwater'")
    if operating_mode not in ("constant_speed", "fixed_deep_water_rpm"):
        raise ValueError("unsupported operating_mode")
    if h_over_t is not None:
        lower, upper = VALIDATED_H_OVER_T_RANGE
        if not lower <= h_over_t <= upper:
            raise ValueError(
                f"h_over_t must be within the published range [{lower}, {upper}]"
            )
    geometry = {
        "lpp_m": basis_geometry["Lpp_m"],
        "breadth_m": basis_geometry["B_m"],
        "draft_m": basis_geometry["draft_m"],
        "displacement_mass_kg": basis_geometry["displacement_mass_kg"],
        "water_density_kg_m3": basis_geometry["water_density_kg_m3"],
    }
    dataset = load_public_mmg_prior_dataset(dataset_path)
    ensemble = generate_target_mmg_prior_ensemble(
        dataset,
        geometry,
        sample_count=sample_count,
        random_seed=random_seed,
    )
    hull_scenarios = build_target_scenarios(basis_geometry)
    _, selected_resistance = _median_resistance_parameters(basis_geometry)
    resistance_index = int(selected_resistance["scenario_id"].rsplit("_", 1)[1])
    resistance_parameters = hull_scenarios[resistance_index]
    resistance_curve = (
        build_mmg_shallow_water_resistance_curve(
            RESISTANCE_SPEED_GRID_MPS,
            resistance_parameters,
            h_over_t,
        )
        if h_over_t is not None
        else build_mmg_resistance_curve(
            RESISTANCE_SPEED_GRID_MPS,
            resistance_parameters,
        )
    )
    coefficient_set = load_wageningen_b_series_coefficients()

    records = []
    for sample in ensemble["samples"]:
        try:
            model, metadata = build_conditional_model(
                sample,
                basis_geometry,
                resistance_curve,
                resistance_parameters,
                coefficient_set,
                y_beta_source=y_beta_source,
                hardware_reference_geometry=reference_geometry,
                h_over_t=h_over_t,
                operating_mode=operating_mode,
            )
            shaft_rps = float(metadata["propeller"]["nominal_shaft_rate_rps"])
            operating_speed = float(metadata["propeller"]["operating_speed_mps"])
            turning_starboard = simulate_turning_circle(
                model,
                shaft_rps,
                "starboard",
                dt_s,
                duration_s,
                initial_speed_mps=operating_speed,
            )
            turning_port = simulate_turning_circle(
                model,
                shaft_rps,
                "port",
                dt_s,
                duration_s,
                initial_speed_mps=operating_speed,
            )
            zigzag_10 = simulate_zigzag(
                model,
                shaft_rps,
                10.0,
                dt_s,
                duration_s,
                initial_speed_mps=operating_speed,
            )
            zigzag_20 = simulate_zigzag(
                model,
                shaft_rps,
                20.0,
                dt_s,
                duration_s,
                initial_speed_mps=operating_speed,
            )
            records.append(
                {
                    "status": "completed",
                    "metadata": metadata,
                    "turning_35_starboard": turning_starboard,
                    "turning_35_port": turning_port,
                    "zigzag_10_10_starboard_first": zigzag_10,
                    "zigzag_20_20_starboard_first": zigzag_20,
                }
            )
        except (ArithmeticError, FloatingPointError, OverflowError, ValueError) as exc:
            reason = str(exc)
            failure_status = (
                "infeasible_operating_point"
                if "no shallow-water equilibrium" in reason
                or "no_fixed_rpm_equilibrium" in reason
                else "model_setup_or_operating_point_failed"
            )
            records.append(
                {
                    "status": failure_status,
                    "sample_id": sample["sample_id"],
                    "source_case_id": sample["source_case_id"],
                    "reason": reason,
                }
            )

    successful = [item for item in records if item["status"] == "completed"]
    summaries = summarize_manoeuvring_records(successful)
    convergence_summary = {}
    for manoeuvre in ("turning_35_starboard", "turning_35_port"):
        flags = [
            item[manoeuvre]["tail_convergence"]["converged_within_5_percent"]
            for item in successful
        ]
        convergence_summary[manoeuvre] = {
            "converged_count": sum(bool(value) for value in flags),
            "not_converged_count": len(flags) - sum(bool(value) for value in flags),
            "sample_count": len(flags),
            "criterion": (
                "both speed and yaw-rate means change by no more than 5% "
                "between adjacent 10-second tail windows"
            ),
        }
    return {
        "schema_version": 1,
        "status": "conditional_single_screw_single_rudder_sensitivity_not_target_validation",
        "target_geometry": basis_geometry,
        "water_domain": water_domain,
        "operating_mode": operating_mode,
        "shallow_water_condition": {
            "enabled": h_over_t is not None,
            "h_over_t": h_over_t,
            "water_depth_m": (
                h_over_t * basis_geometry["draft_m"]
                if h_over_t is not None
                else None
            ),
            "millward_Dk": (
                millward_additional_form_factor(h_over_t)
                if h_over_t is not None
                else 0.0
            ),
            "method": (
                "Millward_1989_resistance_only_increment"
                if h_over_t is not None
                else "deep_water_resistance"
            ),
            "validated_h_over_t_range": list(VALIDATED_H_OVER_T_RANGE),
            "operating_point_policy": (
                "recalculate_propeller_shaft_rate_to_hold_nominal_speed"
                if operating_mode == "constant_speed"
                else "hold_deep_water_shaft_rate_and_solve_equilibrium_speed"
            ),
        },
        "hydrostatic_loading_condition": {
            "reference_seawater_draft_m": reference_geometry["draft_m"],
            "operating_draft_m": basis_geometry["draft_m"],
            "water_density_kg_m3": basis_geometry["water_density_kg_m3"],
            "displacement_volume_m3": basis_geometry["displacement_volume_m3"],
            "Cb": basis_geometry["Cb"],
            "method": (
                "fixed displacement mass and hull-form Cb; adjust volume and "
                "draft for water density"
            ),
        },
        "hardware_reference_geometry": {
            "draft_reference_m": reference_geometry["draft_m"],
            "propeller_diameter_policy": (
                "fixed from the seawater design reference; not rescaled with "
                "freshwater equilibrium draft"
            ),
            "rudder_area_policy": (
                "fixed from the seawater design reference; not rescaled with "
                "freshwater equilibrium draft"
            ),
        },
        "architecture": "single_propeller_single_rudder_fixed_pitch_candidate",
        "hull_model_form": {
            "Y_beta_source": y_beta_source,
            "scope": "Y_beta_only_model_form_branch; all other sample parameters held fixed",
            "formula_source": "Yoshimura_2025_Eq_3_2_merchant_even_keel",
        },
        "sample_count_requested": sample_count,
        "sample_count_completed": len(successful),
        "sample_count_failed": sample_count - len(successful),
        "random_seed": random_seed,
        "nominal_speed_mps": NOMINAL_SPEED_MPS,
        "operating_speed_mps": _distribution(
            [
                float(item["metadata"]["propeller"]["operating_speed_mps"])
                for item in successful
            ]
        ),
        "nominal_speed_kn": NOMINAL_SPEED_MPS * 1.943844492,
        "integration": {
            "method": "RK4",
            "time_step_s": dt_s,
            "duration_s": duration_s,
            "rudder_rate_deg_s": RUDDER_RATE_DEG_S_REFERENCE,
        },
        "resistance": {
            "method": (
                "Holtrop_Mennen_1984_plus_Millward_1989_resistance_increment"
                if h_over_t is not None
                else "Holtrop_Mennen_1984_deep_water"
            ),
            "h_over_t": h_over_t,
            "water_depth_m": (
                h_over_t * basis_geometry["draft_m"]
                if h_over_t is not None
                else None
            ),
            "scenario_id": selected_resistance["scenario_id"],
            "scenario_parameters": selected_resistance["parameters"],
            "speed_domain_mps": list(RESISTANCE_SPEED_GRID_MPS),
            "status": (
                "conditional_shallow_water_resistance_prior_not_measured"
                if h_over_t is not None
                else "median_deep_water_prior_not_measured_resistance"
            ),
            "operating_point_policy": (
                "recalculate_shaft_rate_to_hold_4p5_mps"
                if operating_mode == "constant_speed"
                else "hold_deep_water_shaft_rate_and_solve_equilibrium_speed"
            ),
        },
        "propeller_candidate": {
            "series": "Wageningen_B_series",
            "blade_count": BLADE_COUNT,
            "expanded_area_ratio": EXPANDED_AREA_RATIO,
            "pitch_diameter_ratio": PITCH_DIAMETER_RATIO,
            "position_x_over_lpp": PROP_X_OVER_LPP,
            "status": "cross_reference_geometry_candidate_not_target_selection",
        },
        "rudder_candidate": {
            "area_ratio": RUDDER_AREA_REFERENCE_RATIO,
            "aspect_ratio_assumption": RUDDER_ASPECT_RATIO_ASSUMPTION,
            "x_over_lpp": RUDDER_X_OVER_LPP,
            "max_angle_deg": RUDDER_MAX_DEG,
            "rate_deg_s": RUDDER_RATE_DEG_S_REFERENCE,
            "status": "scaled_N7_rudder_area_ratio_and_conventional_rudder_assumption",
        },
        "manoeuvring_summaries": summaries,
        "turning_tail_convergence": convergence_summary,
        "scenario_records": records,
        "limitations": [
            (
                "This branch assumes one fixed-pitch propeller and one conventional "
                "rudder; target architecture is unconfirmed."
            ),
            (
                "Hull derivatives and interaction coefficients are public "
                "single-propeller/single-rudder empirical priors, not target measurements."
            ),
            (
                "Added-mass ratios are approximate Motora chart readings; xG and yaw "
                "inertia are cross-reference/sensitivity assumptions."
            ),
            (
                "The propeller diameter is an empirical Dp/d prior and the B-series "
                "geometry is a candidate, not a measured target propeller."
            ),
            (
                "The rudder area ratio is scaled from N7, while rudder aspect ratio "
                "and actuator limits are assumptions/cross-references."
            ),
            (
                "Freshwater uses a static density-adjusted draft while physical "
                "propeller diameter and rudder area remain fixed at the reference "
                "hardware geometry; squat and trim are not modelled."
            ),
            (
                "The Millward correction, when enabled, modifies only the "
                "frictional-resistance term; hull derivatives, added masses, "
                "wake, thrust deduction and rudder interaction remain deep-water priors."
            ),
            (
                "The fixed-deep-water-RPM branch solves a steady equilibrium speed; "
                "it does not simulate an engine governor, torque limit or transient shaft dynamics."
            ),
            (
                "The shallow-water source validation is based on a TPTR pusher-barge, "
                "not this provisional single-screw cargo design."
            ),
            (
                "No squat, trim, under-keel-clearance feedback, bank forces, current "
                "or wind effects are included."
            ),
            (
                "No independent target-vessel turning or zig-zag trials are "
                "available; this is not physical validation."
            ),
        ],
        "target_vessel_parameter_file_updated": False,
        "target_vessel_physical_validation_claimed": False,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--sample-count", type=int, default=20)
    parser.add_argument("--seed", type=int, default=20261210)
    parser.add_argument("--dt-s", type=float, default=0.05)
    parser.add_argument("--duration-s", type=float, default=120.0)
    parser.add_argument(
        "--water-domain",
        choices=("seawater", "freshwater"),
        default="seawater",
    )
    parser.add_argument(
        "--operating-mode",
        choices=("constant_speed", "fixed_deep_water_rpm"),
        default="constant_speed",
        help=(
            "Maintain 4.5 m/s by re-solving shaft rate, or hold the deep-water "
            "shaft rate and solve the shallow-water equilibrium speed."
        ),
    )
    parser.add_argument(
        "--h-over-t",
        type=float,
        help=(
            "Optional water-depth/draft ratio. Applies the published Millward "
            "viscous-resistance increment only; valid range 1.2-19.3."
        ),
    )
    parser.add_argument(
        "--y-beta-source",
        choices=("knn_s1_s20", "yoshimura_2025_formula"),
        default="knn_s1_s20",
    )
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    if args.sample_count < 1 or args.dt_s <= 0.0 or args.duration_s <= 0.0:
        parser.error("sample count, timestep and duration must be positive")
    try:
        report = run_sensitivity(
            args.design_basis,
            args.dataset,
            args.sample_count,
            args.seed,
            args.dt_s,
            args.duration_s,
            y_beta_source=args.y_beta_source,
            water_domain=args.water_domain,
            h_over_t=args.h_over_t,
            operating_mode=args.operating_mode,
        )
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
