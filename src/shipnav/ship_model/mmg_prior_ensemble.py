"""Joint scenario ensemble from public MMG hull and added-mass priors.

The ensemble preserves cross-coefficient dependence by drawing each hull case as
a complete vector from the nearest public S1-S20 neighbours. Added-mass and CG
ranges are sampled independently from explicitly labelled engineering brackets.
This is a sensitivity ensemble, not a Bayesian posterior or confidence interval.
"""

from __future__ import annotations

from math import isfinite
from typing import Any

import numpy as np

from shipnav.ship_model.mmg_added_mass_prior import estimate_motora_added_mass_prior
from shipnav.ship_model.mmg_empirical_prior import (
    AUXILIARY_GEOMETRY_COLUMNS,
    EFFECTIVE_DERIVATIVE_COLUMNS,
    INTERACTION_COLUMNS,
    PublicMMGPriorDataset,
    estimate_public_mmg_prior,
    reconstruct_raw_beta_derivatives,
    transform_yoshimura_effective_coefficients_to_project_enu,
)


def _positive(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} must be finite and positive")
    return result


def _ordered_range(values: tuple[float, float], name: str) -> tuple[float, float]:
    if len(values) != 2:
        raise ValueError(f"{name} must contain exactly two values")
    lower, upper = float(values[0]), float(values[1])
    if not isfinite(lower) or not isfinite(upper) or lower > upper:
        raise ValueError(f"{name} must be a finite ordered pair")
    return lower, upper


def generate_target_mmg_prior_ensemble(
    dataset: PublicMMGPriorDataset,
    geometry: dict[str, float],
    sample_count: int = 1000,
    random_seed: int = 20261209,
    x_g_over_lpp_range: tuple[float, float] = (-0.01, 0.035),
    kzz_over_lpp: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Generate a reproducible single-screw/single-rudder prior ensemble.

    Each draw selects one complete hull/interaction row from the kNN neighbour
    set using its normalized inverse-distance weight. Motora m_x/m, m_y/m and
    added yaw-radius brackets, plus the separate k_zz/L cross-reference bracket,
    are sampled uniformly. x_G/L is sampled uniformly over its declared range.

    The output is conditional on the single-propeller/single-rudder deep-water
    empirical database and must not be transferred to other layouts or shallow
    water without separate evidence.
    """
    if isinstance(sample_count, bool) or not isinstance(sample_count, int):
        raise ValueError("sample_count must be an integer")
    if sample_count < 1:
        raise ValueError("sample_count must be positive")
    if isinstance(random_seed, bool) or not isinstance(random_seed, int):
        raise ValueError("random_seed must be an integer")

    required_geometry = (
        "lpp_m",
        "breadth_m",
        "draft_m",
        "displacement_mass_kg",
        "water_density_kg_m3",
    )
    missing = [name for name in required_geometry if name not in geometry]
    if missing:
        raise ValueError(f"geometry is missing required fields: {missing}")
    length = _positive(geometry["lpp_m"], "lpp_m")
    breadth = _positive(geometry["breadth_m"], "breadth_m")
    draft = _positive(geometry["draft_m"], "draft_m")
    mass = _positive(geometry["displacement_mass_kg"], "displacement_mass_kg")
    density = _positive(geometry["water_density_kg_m3"], "water_density_kg_m3")
    xg_min, xg_max = _ordered_range(
        x_g_over_lpp_range,
        "x_g_over_lpp_range",
    )

    volume = mass / density
    cb = volume / (length * breadth * draft)
    target_features = {
        "L_over_B": length / breadth,
        "B_over_d": breadth / draft,
        "C_B": cb,
    }
    hull_prior = estimate_public_mmg_prior(dataset, target_features)
    if hull_prior["status"] != "in_domain_empirical_prior":
        raise ValueError(
            "target geometry is outside the public empirical-prior feature domain"
        )

    neighbours = hull_prior["neighbour_selection"]["cases"]
    case_index = {case_id: index for index, case_id in enumerate(dataset.case_ids)}
    neighbour_indices = np.asarray(
        [case_index[item["case_id"]] for item in neighbours],
        dtype=int,
    )
    neighbour_weights = np.asarray(
        [item["weight"] for item in neighbours],
        dtype=float,
    )
    neighbour_weights /= np.sum(neighbour_weights)

    added_prior = estimate_motora_added_mass_prior(
        lpp_m=length,
        breadth_m=breadth,
        draft_m=draft,
        block_coefficient=cb,
        displacement_mass_kg=mass,
        water_density_kg_m3=density,
        x_g_over_lpp_range=(xg_min, xg_max),
        kzz_over_lpp=kzz_over_lpp,
    )
    chart = added_prior["mass_ratio_chart_readings"]
    mx_bounds = (chart["m_x_over_m"]["minimum"], chart["m_x_over_m"]["maximum"])
    my_bounds = (chart["m_y_over_m"]["minimum"], chart["m_y_over_m"]["maximum"])
    kappa_bounds = (
        chart["kappa_z1_over_lpp"]["minimum"],
        chart["kappa_z1_over_lpp"]["maximum"],
    )
    kzz_bounds = (
        added_prior["yaw_gyration_prior"]["minimum"],
        added_prior["yaw_gyration_prior"]["maximum"],
    )
    m_prime = added_prior["nondimensional_mass_scale"]["m_prime"]

    rng = np.random.default_rng(random_seed)
    chosen_indices = rng.choice(
        neighbour_indices,
        size=sample_count,
        replace=True,
        p=neighbour_weights,
    )
    samples: list[dict[str, Any]] = []

    for sample_id, row_index in enumerate(chosen_indices):
        case_id = dataset.case_ids[int(row_index)]
        source_effective = {
            name: float(dataset.values[name][row_index])
            for name in EFFECTIVE_DERIVATIVE_COLUMNS
        }
        project_effective = transform_yoshimura_effective_coefficients_to_project_enu(
            source_effective
        )

        mx_ratio = float(rng.uniform(*mx_bounds))
        my_ratio = float(rng.uniform(*my_bounds))
        kappa = float(rng.uniform(*kappa_bounds))
        kzz = float(rng.uniform(*kzz_bounds))
        xg_ratio = float(rng.uniform(xg_min, xg_max))
        mx_prime = mx_ratio * m_prime
        my_prime = my_ratio * m_prime

        source_raw = reconstruct_raw_beta_derivatives(
            source_effective,
            added_mass_x_prime=mx_prime,
            added_mass_y_prime=my_prime,
            x_G_over_L=xg_ratio,
        )
        raw_project = {
            name: project_effective[name]
            for name in project_effective
            if name not in ("X_beta_r_plus_m_y", "X_rr_plus_xG_m_y", "Y_r_minus_m_x")
        }
        raw_project.update(
            {
                "X_beta_r": -source_raw["X_beta_r"],
                "X_rr": source_raw["X_rr"],
                "Y_r": source_raw["Y_r"],
            }
        )

        interaction = {
            name: float(dataset.values[name][row_index])
            for name in INTERACTION_COLUMNS
        }
        # Yoshimura 2025 Eqs. (3.10)-(3.11) relate epsilon to the effective
        # propeller and rudder wake fractions for merchant ships:
        # epsilon = 0.426/(1-w_P) + 0.397.
        epsilon = interaction["epsilon"]
        epsilon_intercept = 0.397
        epsilon_numerator = 0.426
        if epsilon <= epsilon_intercept + epsilon_numerator:
            raise ValueError(
                "source epsilon cannot be inverted to a physical 1-w_P in (0, 1]"
            )
        one_minus_w_p = epsilon_numerator / (epsilon - epsilon_intercept)
        one_minus_w_r = (
            epsilon_numerator + epsilon_intercept * one_minus_w_p
        )
        propeller_wake_prior = {
            "epsilon": epsilon,
            "one_minus_w_P": one_minus_w_p,
            "w_P0": 1.0 - one_minus_w_p,
            "one_minus_w_R": one_minus_w_r,
            "w_R": 1.0 - one_minus_w_r,
            "source": "Yoshimura_2025_Equations_3_10_and_3_11",
            "status": "implied_empirical_wake_prior_not_measured",
        }
        auxiliary = {
            name: float(dataset.values[name][row_index])
            for name in AUXILIARY_GEOMETRY_COLUMNS
        }
        sample = {
            "sample_id": sample_id,
            "source_case_id": case_id,
            "source_case_weight": float(
                neighbour_weights[
                    int(np.flatnonzero(neighbour_indices == row_index)[0])
                ]
            ),
            "geometry": {
                **target_features,
                "Lpp_m": length,
                "B_m": breadth,
                "draft_m": draft,
                "displacement_mass_kg": mass,
                "water_density_kg_m3": density,
            },
            "mass_properties": {
                "m_kg": mass,
                "m_x_over_m": mx_ratio,
                "m_y_over_m": my_ratio,
                "m_x_kg": mx_ratio * mass,
                "m_y_kg": my_ratio * mass,
                "kappa_z1_over_lpp": kappa,
                "J_z_prime": m_prime * kappa**2,
                "J_z_kgm2": mass * (kappa * length) ** 2,
                "k_zz_over_lpp": kzz,
                "I_zG_prime": m_prime * kzz**2,
                "I_zG_kgm2": mass * (kzz * length) ** 2,
                "x_G_over_lpp": xg_ratio,
                "x_G_m": xg_ratio * length,
            },
            "raw_hull_derivatives_project_enu_beta_basis": raw_project,
            "effective_hull_coefficients_project_enu": project_effective,
            "single_screw_single_rudder_interaction": interaction,
            "propeller_wake_prior": propeller_wake_prior,
            "auxiliary_geometry_ratios": {
                "D_p_over_d": auxiliary["D_p_over_d"],
                "D_p_m_prior_only": auxiliary["D_p_over_d"] * draft,
                "A_R_over_Ld": auxiliary["A_R_over_Ld"],
                "A_R_scale_interpretation_confirmed": False,
            },
            "status": "prior_scenario_not_target_identification",
        }
        samples.append(sample)

    coefficient_names = tuple(samples[0]["raw_hull_derivatives_project_enu_beta_basis"])
    physical_names = (
        "m_x_kg",
        "m_y_kg",
        "J_z_kgm2",
        "I_zG_kgm2",
        "x_G_m",
    )
    summary: dict[str, Any] = {}
    for name in coefficient_names:
        values = np.asarray(
            [
                item["raw_hull_derivatives_project_enu_beta_basis"][name]
                for item in samples
            ],
            dtype=float,
        )
        summary[name] = {
            "minimum": float(np.min(values)),
            "q05": float(np.quantile(values, 0.05)),
            "median": float(np.quantile(values, 0.50)),
            "q95": float(np.quantile(values, 0.95)),
            "maximum": float(np.max(values)),
            "mean": float(np.mean(values)),
            "standard_deviation": (
                float(np.std(values, ddof=1)) if sample_count > 1 else 0.0
            ),
        }

    wake_summary = {}
    for name in ("w_P0", "one_minus_w_P", "one_minus_w_R", "w_R"):
        values = np.asarray(
            [item["propeller_wake_prior"][name] for item in samples],
            dtype=float,
        )
        wake_summary[name] = {
            "minimum": float(np.min(values)),
            "q05": float(np.quantile(values, 0.05)),
            "median": float(np.quantile(values, 0.50)),
            "q95": float(np.quantile(values, 0.95)),
            "maximum": float(np.max(values)),
            "mean": float(np.mean(values)),
            "standard_deviation": (
                float(np.std(values, ddof=1)) if sample_count > 1 else 0.0
            ),
        }

    mass_summary = {}
    for name in physical_names:
        values = np.asarray(
            [item["mass_properties"][name] for item in samples],
            dtype=float,
        )
        mass_summary[name] = {
            "minimum": float(np.min(values)),
            "q05": float(np.quantile(values, 0.05)),
            "median": float(np.quantile(values, 0.50)),
            "q95": float(np.quantile(values, 0.95)),
            "maximum": float(np.max(values)),
            "mean": float(np.mean(values)),
            "standard_deviation": (
                float(np.std(values, ddof=1)) if sample_count > 1 else 0.0
            ),
        }

    return {
        "schema_version": 1,
        "status": "joint_empirical_engineering_sensitivity_ensemble",
        "sample_count": sample_count,
        "random_seed": random_seed,
        "target_geometry": {
            **target_features,
            "Lpp_m": length,
            "B_m": breadth,
            "draft_m": draft,
            "displacement_mass_kg": mass,
            "water_density_kg_m3": density,
            "displacement_volume_m3": volume,
        },
        "source_neighbour_set": neighbours,
        "sampling_assumptions": {
            "hull_and_interaction_coefficients": (
                "draw one complete S1-S20 neighbour row with the inverse-distance "
                "weights; this preserves observed within-row coefficient correlation"
            ),
            "added_mass_chart_ratios": (
                "independent uniform draws within Motora chart-reading brackets"
            ),
            "k_zz_over_lpp": (
                "independent uniform draw within separate N7/M1102 "
                "cross-reference bracket"
            ),
            "x_G_over_lpp": (
                "independent uniform draw within the declared "
                "engineering sensitivity range"
            ),
            "D_p_over_d": (
                "inherits the selected S1-S20 case; prior only, not a "
                "target propeller specification"
            ),
            "A_R_over_Ld": (
                "retained as a raw ratio only because its table scale "
                "interpretation is unresolved"
            ),
        },
        "raw_hull_derivative_summary_project_enu_beta_basis": summary,
        "dimensional_mass_property_summary": mass_summary,
        "propeller_wake_prior_summary": wake_summary,
        "applicability": {
            "empirical_database_architecture": "single_propeller_single_rudder",
            "water_domain": "deep_water",
            "target_vessel_physical_validation": False,
            "target_configuration_updated": False,
            "shallow_water_or_bank_effects_included": False,
        },
        "uncertainty_warning": (
            "This is a reproducible engineering sensitivity ensemble. Its sample "
            "quantiles are not Bayesian posterior intervals or calibrated confidence "
            "intervals. Motora chart brackets, kNN case weights, and xG/kzz "
            "represent different uncertainty sources."
        ),
        "samples": samples,
    }
