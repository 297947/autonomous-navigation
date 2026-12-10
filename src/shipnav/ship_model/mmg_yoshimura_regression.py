"""Published Yoshimura regression baselines for early-stage MMG parameter estimates.

The 2025 formula set is applied to merchant-ship, even-keel geometry. It is
kept separate from the S1-S20 nearest-neighbour prior and from the Motora
added-mass prior. Only coefficients explicitly given by the published
regressions are returned; missing propeller and rudder particulars are not
invented.

Coordinate conventions:
- source: x forward, y starboard-positive, positive clockwise yaw;
- project: x forward, y port-positive, positive counter-clockwise yaw;
- standard beta is positive for port drift and is unchanged by this conversion.
"""

from __future__ import annotations

from math import isfinite, pi
from typing import Any, Literal

VesselCategory = Literal["merchant", "fishing"]


def _positive(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} must be finite and positive")
    return result


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def estimate_yoshimura_2025_published_regression(
    lpp_m: float,
    breadth_m: float,
    draft_m: float,
    block_coefficient: float,
    vessel_category: VesselCategory = "merchant",
    trim_over_mean_draft: float = 0.0,
    one_minus_w_p: float | None = None,
) -> dict[str, Any]:
    """Calculate the published even-keel linear hull and interaction formulas.

    Source: Yoshimura et al. (2025), J-JASNAOE 41, pp. 21-33:
      - Eq. (3.2): even-keel linear hull derivatives;
      - Eq. (3.8): rudder/hull interaction coefficients;
      - Eq. (3.9): k_x;
      - Eqs. (3.10)-(3.11): epsilon and rudder effective wake.

    The source defines k = 2*d_em/L. The 2025 trim corrections in Eq. (3.4)
    are deliberately not applied here; this implementation is restricted to
    even-keel input until the full trim equation transcription is independently
    checked. A non-zero trim therefore fails closed.

    Returns both the source coefficient basis and the exact sign-transformed
    project ENU basis. Added-mass-combined coefficients remain combined.
    """
    length = _positive(lpp_m, "lpp_m")
    breadth = _positive(breadth_m, "breadth_m")
    draft = _positive(draft_m, "draft_m")
    cb = _positive(block_coefficient, "block_coefficient")
    trim = _finite(trim_over_mean_draft, "trim_over_mean_draft")
    if vessel_category not in ("merchant", "fishing"):
        raise ValueError("vessel_category must be 'merchant' or 'fishing'")
    if abs(trim) > 1.0e-12:
        raise NotImplementedError(
            "2025 trim correction Eq. (3.4) is not enabled; use even-keel input"
        )
    if not 0.0 < cb < 1.0:
        raise ValueError("block_coefficient must be between zero and one")

    l_over_b = length / breadth
    b_over_d = breadth / draft
    cb_b_over_l = cb / l_over_b
    k = 2.0 * draft / length

    # Eq. (3.2): published source-coordinate even-keel linear derivatives.
    y_beta_source = 0.5 * pi * k + 1.3 * cb_b_over_l
    y_r_minus_m_x_source = 0.38 * cb_b_over_l
    n_beta_source = 1.05 * k
    n_r_source = -0.56 * k + k**2

    # Convert source y-starboard / clockwise-yaw signs to project ENU.
    # beta is unchanged; Y and N change sign, while r also changes sign.
    source_linear = {
        "Y_beta": y_beta_source,
        "Y_r_minus_m_x": y_r_minus_m_x_source,
        "N_beta": n_beta_source,
        "N_r": n_r_source,
    }
    project_linear = {
        "Y_beta": -y_beta_source,
        "Y_r_minus_m_x": y_r_minus_m_x_source,
        "N_beta": -n_beta_source,
        "N_r": n_r_source,
    }

    # Eq. (3.8): interaction coefficients. The target is an ordinary cargo ship,
    # hence the merchant-ship branch is the default.
    if vessel_category == "merchant":
        one_minus_t_r = 0.503 + 1.93 * cb_b_over_l
        a_h = 3.10 * cb_b_over_l
        x_h_over_lpp = -0.416
        epsilon_intercept = 0.397
        epsilon_numerator = 0.426
    else:
        one_minus_t_r = 0.503 + 1.93 * cb_b_over_l
        a_h = 1.42 * cb_b_over_l
        x_h_over_lpp = -0.487
        epsilon_intercept = 0.338
        epsilon_numerator = 0.559

    # Eq. (3.9).
    k_x = 0.555

    epsilon = None
    one_minus_w_r = None
    if one_minus_w_p is not None:
        wake = _finite(one_minus_w_p, "one_minus_w_p")
        if not 0.0 < wake <= 1.0:
            raise ValueError("one_minus_w_p must be in (0, 1]")
        # Eq. (3.10): epsilon=(1-w_R)/(1-w_P).
        epsilon = epsilon_numerator / wake + epsilon_intercept
        # Eq. (3.11): direct regression for the rudder effective wake.
        one_minus_w_r = epsilon_intercept + epsilon_numerator * wake

    # 2011 formula set is retained as a historical interaction cross-check,
    # not substituted for the updated 2025 merchant-ship regressions.
    if vessel_category == "merchant":
        legacy_a_h = 2.10 * cb_b_over_l
        legacy_epsilon_intercept = -1.82
        legacy_epsilon_numerator = 2.26
    else:
        legacy_a_h = 4.00 * cb_b_over_l
        legacy_epsilon_intercept = -0.93
        legacy_epsilon_numerator = 1.81
    legacy_interactions = {
        "one_minus_t_R": 0.61 + 0.32 * trim,
        "a_H": legacy_a_h,
        "x_H_over_Lpp": -0.4,
        "k_x": 0.55,
        "gamma_R": 2.06 * cb_b_over_l + 0.14,
        "l_R_over_Lpp": -0.9,
        "epsilon": (
            legacy_epsilon_numerator / one_minus_w_p
            + legacy_epsilon_intercept
            if one_minus_w_p is not None
            else None
        ),
    }

    return {
        "status": "published_formula_even_keel_prior",
        "source": {
            "authors": "Yoshimura et al.",
            "year": 2025,
            "title": (
                "Practical Maneuvering Prediction Method from the principal "
                "particulars of ship"
            ),
            "doi": "10.2534/jjasnaoe.41.21",
            "locators": {
                "linear_hull_derivatives": "Equation_3.2",
                "rudder_hull_interaction": "Equation_3.8",
                "rudder_propeller_stream": "Equation_3.9",
                "epsilon": "Equation_3.10",
                "rudder_effective_wake": "Equation_3.11",
            },
        },
        "input_geometry": {
            "Lpp_m": length,
            "breadth_m": breadth,
            "draft_m": draft,
            "Cb": cb,
            "L_over_B": l_over_b,
            "B_over_d": b_over_d,
            "CbB_over_L": cb_b_over_l,
            "k_2d_over_L": k,\n            "k_definition_source": "Yoshimura_Masumoto_2011_Section_3_1",
            "trim_over_mean_draft": trim,
            "vessel_category": vessel_category,
        },
        "source_coordinate_linear_coefficients": source_linear,
        "project_enu_linear_coefficients": project_linear,
        "project_enu_effective_interaction_coefficients": {
            "one_minus_t_R": one_minus_t_r,
            "a_H": a_h,
            "x_H_over_Lpp": x_h_over_lpp,
            "k_x": k_x,
            "epsilon": epsilon,
            "one_minus_w_R": one_minus_w_r,
            "one_minus_w_P_input": one_minus_w_p,
        },
        "legacy_2011_interaction_reference_not_primary": {
            "source": {
                "authors": "Yoshimura and Masumoto",
                "year": 2011,
                "doi": "10.2534/jjasnaoe.14.63",
                "locators": ["Equations_4.6_and_4.7"],
            },
            "values": legacy_interactions,
        },
        "coordinate_transform": {
            "source_axes": "x_forward_y_starboard_positive_positive_clockwise_yaw",
            "project_axes": "x_forward_y_port_positive_positive_counter_clockwise_yaw",
            "beta": "unchanged_positive_for_port_drift",
            "Y_beta_and_N_beta": "sign_reversed",
            "Y_r_minus_m_x_and_N_r": "sign_unchanged",
        },
        "applicability": {
            "source_database": "30 ships / 32 captive-test loading conditions",
            "source_propulsion_architecture": "single_propeller_single_rudder",
            "target_category": vessel_category,
            "water_domain": "deep_water_even_keel",
            "trim_correction_applied": False,
            "nonlinear_hull_derivatives_supplied": False,
            "added_mass_supplied": False,
            "propeller_open_water_curve_supplied": False,
            "target_vessel_physical_validation": False,
        },
        "limitations": [
            (
                "These are published regression point estimates, not "
                "target-vessel measurements."
            ),
            (
                "The formula set does not provide the full 16-term hull derivative set "
                "in this function."
            ),
            "The target propulsion architecture remains unconfirmed.",
            (
                "Epsilon and one_minus_w_R are returned only when one_minus_w_P " 
                "is independently supplied."
            ),
            (
                "The even-keel implementation rejects non-zero trim rather than " 
                "guessing the Eq. (3.4) transcription."
            ),
        ],
    }


def compare_yoshimura_formula_with_empirical_prior(
    formula: dict[str, Any],
    empirical_prior: dict[str, Any],
) -> dict[str, Any]:
    """Compare common coefficients without converting them into a fitted blend."""
    formula_values = formula.get("project_enu_linear_coefficients", {})
    prior_values = empirical_prior.get("project_enu_effective_hull_coefficients", {})
    interactions = formula.get(
        "project_enu_effective_interaction_coefficients", {}
    )
    prior_interactions = empirical_prior.get(
        "single_screw_single_rudder_interaction_priors", {}
    )

    comparisons: dict[str, Any] = {}
    for name, value in formula_values.items():
        prior = prior_values.get(name)
        if prior is None:
            continue
        prior_mean = float(prior["weighted_mean"])
        comparisons[name] = {
            "published_formula": float(value),
            "knn_prior_mean": prior_mean,
            "absolute_difference": abs(float(value) - prior_mean),
            "relative_difference_percent": (
                100.0 * (float(value) - prior_mean) / abs(prior_mean)
                if abs(prior_mean) > 1.0e-12
                else None
            ),
            "knn_weighted_spread": float(prior["weighted_spread"]),
        }

    interaction_name_map = {
        "one_minus_t_R": "one_minus_t_R",
        "a_H": "a_H",
        "x_H_over_Lpp": "x_H_over_L",
        "k_x": "k_x",
    }
    for formula_name, prior_name in interaction_name_map.items():
        if formula_name not in interactions or prior_name not in prior_interactions:
            continue
        value = float(interactions[formula_name])
        prior = prior_interactions[prior_name]
        prior_mean = float(prior["weighted_mean"])
        comparisons[formula_name] = {
            "published_formula": value,
            "knn_prior_mean": prior_mean,
            "absolute_difference": abs(value - prior_mean),
            "relative_difference_percent": (
                100.0 * (value - prior_mean) / abs(prior_mean)
                if abs(prior_mean) > 1.0e-12
                else None
            ),
            "knn_weighted_spread": float(prior["weighted_spread"]),
        }

    legacy = formula.get("legacy_2011_interaction_reference_not_primary", {}).get(
        "values", {}
    )
    for formula_name, prior_name in (
        ("gamma_R", None),
        ("l_R_over_Lpp", "l_R_over_L"),
        ("one_minus_t_R", "one_minus_t_R"),
        ("a_H", "a_H"),
        ("x_H_over_Lpp", "x_H_over_L"),
        ("k_x", "k_x"),
    ):
        if formula_name not in legacy:
            continue
        if formula_name == "gamma_R":
            gamma_plus = prior_interactions.get("gamma_R_plus")
            gamma_minus = prior_interactions.get("gamma_R_minus")
            if gamma_plus is None or gamma_minus is None:
                continue
            prior_mean = 0.5 * (
                float(gamma_plus["weighted_mean"])
                + float(gamma_minus["weighted_mean"])
            )
            spread = 0.5 * (
                float(gamma_plus["weighted_spread"])
                + float(gamma_minus["weighted_spread"])
            )
        else:
            prior = prior_interactions.get(prior_name)
            if prior is None:
                continue
            prior_mean = float(prior["weighted_mean"])
            spread = float(prior["weighted_spread"])
        value = float(legacy[formula_name])
        comparisons[f"legacy_2011_{formula_name}"] = {
            "published_formula": value,
            "knn_prior_mean": prior_mean,
            "absolute_difference": abs(value - prior_mean),
            "relative_difference_percent": (
                100.0 * (value - prior_mean) / abs(prior_mean)
                if abs(prior_mean) > 1.0e-12
                else None
            ),
            "knn_weighted_spread": spread,
        }

    return {
        "status": "formula_vs_knn_consistency_check_not_external_validation",
        "coefficient_comparisons": comparisons,
        "evidence_relationship": (
            "The published formulas and the S1-S20 subset are related to the "
            "Yoshimura captive-test database; this is a model-form/transcription "
            "consistency check, not independent external validation."
        ),
        "interpretation": (
            "Differences are retained as model-form/source dispersion. Do not average "
            "the published formula and kNN prior into one coefficient without a "
            "separate calibration or validation basis."
        ),
    }
