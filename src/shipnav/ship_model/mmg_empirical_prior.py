"""Public-data empirical MMG priors from the Yoshimura S1-S20 subset.

The published table reports several added-mass-combined coefficients, not all
raw MMG derivatives. This module preserves the published effective basis and
only reconstructs raw terms when the user supplies the missing added masses
and x_G in the exact source nondimensionalization.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass
from math import isfinite
from pathlib import Path
from typing import Any

import numpy as np

DEFAULT_DATASET = Path(
    "data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv"
)

FEATURE_COLUMNS = ("L_over_B", "B_over_d", "C_B")
EFFECTIVE_DERIVATIVE_COLUMNS = (
    "X_beta_beta",
    "X_beta_r_minus_m_y",
    "X_rr_plus_xG_m_y",
    "X_beta4",
    "Y_beta",
    "Y_r_minus_m_x",
    "Y_beta3",
    "Y_beta2_r",
    "Y_beta_r2",
    "Y_r3",
    "N_beta",
    "N_r",
    "N_beta3",
    "N_beta2_r",
    "N_beta_r2",
    "N_r3",
)
INTERACTION_COLUMNS = (
    "one_minus_t_R",
    "a_H",
    "x_H_over_L",
    "epsilon",
    "k_x",
    "gamma_R_plus",
    "gamma_R_minus",
    "l_R_over_L",
)
AUXILIARY_GEOMETRY_COLUMNS = (
    "x_G_over_L_pct",
    "D_p_over_d",
    "A_R_over_Ld",
    "D_p_over_H",
)


@dataclass(frozen=True)
class PublicMMGPriorDataset:
    """An anonymized table of public captive-model-test parameter cases."""

    case_ids: tuple[str, ...]
    values: dict[str, np.ndarray]


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def load_public_mmg_prior_dataset(
    path: Path = DEFAULT_DATASET,
) -> PublicMMGPriorDataset:
    """Load and validate the public 20-case empirical-prior table."""
    required = (
        "case_id",
        *FEATURE_COLUMNS,
        *EFFECTIVE_DERIVATIVE_COLUMNS,
        *INTERACTION_COLUMNS,
        *AUXILIARY_GEOMETRY_COLUMNS,
    )
    with path.open("r", encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None:
            raise ValueError("empirical-prior CSV header is required")
        missing = sorted(set(required) - set(reader.fieldnames))
        if missing:
            raise ValueError(f"empirical-prior CSV is missing columns: {missing}")
        rows = list(reader)

    if len(rows) != 20:
        raise ValueError(
            f"the audited public S1-S20 subset must contain 20 cases; found {len(rows)}"
        )
    case_ids = tuple(row["case_id"].strip() for row in rows)
    if any(not case_id for case_id in case_ids):
        raise ValueError("case_id values must be non-empty")
    if len(set(case_ids)) != len(case_ids):
        raise ValueError("case_id values must be unique")

    numeric_columns = required[1:]
    values = {}
    for column in numeric_columns:
        parsed = []
        for row in rows:
            try:
                numeric_value = float(row[column])
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"{column} in {row['case_id']} must be numeric"
                ) from exc
            parsed.append(_finite(numeric_value, f"{column} in {row['case_id']}"))
        values[column] = np.asarray(parsed, dtype=float)
    if any(array.size != len(rows) for array in values.values()):
        raise ValueError("all empirical-prior columns must have equal length")
    return PublicMMGPriorDataset(case_ids=case_ids, values=values)


def _feature_matrix(dataset: PublicMMGPriorDataset) -> np.ndarray:
    return np.column_stack([dataset.values[name] for name in FEATURE_COLUMNS])


def _normalized_distances(
    matrix: np.ndarray,
    target: np.ndarray,
) -> np.ndarray:
    ranges = np.ptp(matrix, axis=0)
    if np.any(ranges <= 0.0):
        raise ValueError("empirical-prior feature ranges must be non-zero")
    return np.sqrt(np.mean(((matrix - target) / ranges) ** 2, axis=1))


def _inverse_distance_weights(
    distances: np.ndarray,
    indices: np.ndarray,
    power: float = 2.0,
) -> np.ndarray:
    selected = distances[indices]
    exact = np.flatnonzero(selected <= 1.0e-12)
    if exact.size:
        weights = np.zeros(indices.size, dtype=float)
        weights[exact[0]] = 1.0
        return weights
    raw = 1.0 / np.maximum(selected, 1.0e-12) ** power
    return raw / np.sum(raw)


def _select_k_by_leave_one_out(
    dataset: PublicMMGPriorDataset,
    candidates: tuple[int, ...] = (3, 4, 5, 6, 8, 10, 12, 15),
) -> dict[str, Any]:
    matrix = _feature_matrix(dataset)
    target_values = np.column_stack(
        [dataset.values[name] for name in EFFECTIVE_DERIVATIVE_COLUMNS]
    )
    feature_ranges = np.ptp(matrix, axis=0)
    coefficient_scales = np.std(target_values, axis=0, ddof=1)
    coefficient_scales = np.where(coefficient_scales > 1.0e-12, coefficient_scales, 1.0)

    scores: dict[int, float] = {}
    for k in candidates:
        if k >= len(dataset.case_ids):
            continue
        normalized_errors = []
        for holdout in range(len(dataset.case_ids)):
            keep = np.asarray(
                [index for index in range(len(dataset.case_ids)) if index != holdout],
                dtype=int,
            )
            distances = np.sqrt(
                np.mean(
                    (
                        (matrix[keep] - matrix[holdout])
                        / feature_ranges
                    )
                    ** 2,
                    axis=1,
                )
            )
            nearest_local = np.argsort(distances)[:k]
            nearest = keep[nearest_local]
            weights = _inverse_distance_weights(
                np.concatenate((distances, np.zeros(0))),
                nearest_local,
            )
            prediction = np.sum(
                target_values[nearest] * weights[:, None],
                axis=0,
            )
            normalized_errors.extend(
                ((prediction - target_values[holdout]) / coefficient_scales) ** 2
            )
        scores[k] = float(np.sqrt(np.mean(normalized_errors)))

    best_k = min(scores, key=scores.get)
    return {
        "selected_k": int(best_k),
        "leave_one_out_normalized_rmse_by_k": {
            str(k): value for k, value in scores.items()
        },
        "selection_method": (
            "minimum pooled leave-one-out normalized RMSE across 16 published "
            "effective hull-force coefficients"
        ),
    }


PROJECT_ENU_COEFFICIENT_RENAMES = {
    "X_beta_r_minus_m_y": "X_beta_r_plus_m_y",
}
PROJECT_ENU_EFFECTIVE_DERIVATIVE_COLUMNS = tuple(
    PROJECT_ENU_COEFFICIENT_RENAMES.get(name, name)
    for name in EFFECTIVE_DERIVATIVE_COLUMNS
)
PROJECT_ENU_SIGN_FACTORS = {
    "X_beta_r_minus_m_y": -1.0,
    "Y_beta": -1.0,
    "Y_beta3": -1.0,
    "Y_beta_r2": -1.0,
    "N_beta": -1.0,
    "N_beta3": -1.0,
    "N_beta_r2": -1.0,
}


def transform_yoshimura_effective_coefficients_to_project_enu(
    source_coefficients: dict[str, float],
) -> dict[str, float]:
    """Transform source MMG table signs to x-forward/y-port/yaw-port-positive.

    The Yoshimura source convention uses y-starboard and positive clockwise yaw.
    The cited Yoshimura standard method uses y-starboard-positive, z-down axes
    and beta=-atan(v_m/u), so beta is positive for port drift. Beta is unchanged
    in project ENU; r, lateral force and yaw moment change sign. The 2025
    Guzelbulut wrapper article prints beta=asin(v_G/U) in Eq. 3, which is not
    consistent with the cited standard-method definition; the database transform
    follows the original Yoshimura standard basis and records that source caveat.
    The returned mapping renames the transformed X coupling to reflect its ENU
    added-mass sign.
    """
    missing = [
        name for name in EFFECTIVE_DERIVATIVE_COLUMNS if name not in source_coefficients
    ]
    if missing:
        raise ValueError(f"source coefficient mapping is missing: {missing}")
    transformed = {}
    for name in EFFECTIVE_DERIVATIVE_COLUMNS:
        value = _finite(source_coefficients[name], name)
        project_name = PROJECT_ENU_COEFFICIENT_RENAMES.get(name, name)
        transformed[project_name] = value * PROJECT_ENU_SIGN_FACTORS.get(name, 1.0)
    return transformed


def evaluate_project_enu_effective_hull_polynomial(
    beta_rad: float,
    r_prime: float,
    coefficients: dict[str, float],
) -> dict[str, float]:
    """Evaluate the source-table effective hull polynomial after ENU sign conversion.

    Returns nondimensional polynomial terms only; straight resistance and the
    separate added-mass couplings in the equations of motion are not included.
    """
    beta = _finite(beta_rad, "beta_rad")
    yaw = _finite(r_prime, "r_prime")
    missing = [
        name
        for name in PROJECT_ENU_EFFECTIVE_DERIVATIVE_COLUMNS
        if name not in coefficients
    ]
    if missing:
        raise ValueError(f"project ENU coefficient mapping is missing: {missing}")

    x_value = (
        _finite(coefficients["X_beta_beta"], "X_beta_beta") * beta**2
        + _finite(coefficients["X_beta_r_plus_m_y"], "X_beta_r_plus_m_y")
        * beta
        * yaw
        + _finite(coefficients["X_rr_plus_xG_m_y"], "X_rr_plus_xG_m_y")
        * yaw**2
        + _finite(coefficients["X_beta4"], "X_beta4") * beta**4
    )
    y_value = (
        _finite(coefficients["Y_beta"], "Y_beta") * beta
        + _finite(coefficients["Y_r_minus_m_x"], "Y_r_minus_m_x") * yaw
        + _finite(coefficients["Y_beta3"], "Y_beta3") * beta**3
        + _finite(coefficients["Y_beta2_r"], "Y_beta2_r") * beta**2 * yaw
        + _finite(coefficients["Y_beta_r2"], "Y_beta_r2") * beta * yaw**2
        + _finite(coefficients["Y_r3"], "Y_r3") * yaw**3
    )
    n_value = (
        _finite(coefficients["N_beta"], "N_beta") * beta
        + _finite(coefficients["N_r"], "N_r") * yaw
        + _finite(coefficients["N_beta3"], "N_beta3") * beta**3
        + _finite(coefficients["N_beta2_r"], "N_beta2_r") * beta**2 * yaw
        + _finite(coefficients["N_beta_r2"], "N_beta_r2") * beta * yaw**2
        + _finite(coefficients["N_r3"], "N_r3") * yaw**3
    )
    return {
        "x_effective_polynomial_prime": x_value,
        "y_effective_polynomial_prime": y_value,
        "n_effective_polynomial_prime": n_value,
    }


def reconstruct_raw_beta_derivatives(
    effective_coefficients: dict[str, float],
    added_mass_x_prime: float,
    added_mass_y_prime: float,
    x_G_over_L: float,
) -> dict[str, float]:
    """Recover raw derivatives in the original Yoshimura source basis.

    The published table reports X_beta_r - m_y', X_rr + x_G' m_y', and
    Y_r - m_x'. The other 13 hull derivatives are already directly tabulated.
    Apply the source-to-project ENU transformation only after this reconstruction;
    in particular, raw X_beta_r changes sign while X_rr and Y_r do not.
    """
    mx = _finite(added_mass_x_prime, "added_mass_x_prime")
    my = _finite(added_mass_y_prime, "added_mass_y_prime")
    xg = _finite(x_G_over_L, "x_G_over_L")
    required = (
        "X_beta_r_minus_m_y",
        "X_rr_plus_xG_m_y",
        "Y_r_minus_m_x",
    )
    missing = [name for name in required if name not in effective_coefficients]
    if missing:
        raise ValueError(f"effective coefficient mapping is missing: {missing}")

    result = dict(effective_coefficients)
    result["X_beta_r"] = _finite(
        result["X_beta_r_minus_m_y"], "X_beta_r_minus_m_y"
    ) + my
    result["X_rr"] = _finite(
        result["X_rr_plus_xG_m_y"], "X_rr_plus_xG_m_y"
    ) - xg * my
    result["Y_r"] = _finite(
        result["Y_r_minus_m_x"], "Y_r_minus_m_x"
    ) + mx
    result["reconstruction_basis"] = "raw_beta_derivatives"
    return result


def estimate_public_mmg_prior(
    dataset: PublicMMGPriorDataset,
    target_features: dict[str, float],
    top_k: int | None = None,
) -> dict[str, Any]:
    """Estimate an in-domain empirical prior using geometry-weighted neighbours."""
    missing = [name for name in FEATURE_COLUMNS if name not in target_features]
    if missing:
        raise ValueError(f"target geometry is missing features: {missing}")
    target = np.asarray(
        [_finite(target_features[name], name) for name in FEATURE_COLUMNS],
        dtype=float,
    )
    matrix = _feature_matrix(dataset)
    minima = np.min(matrix, axis=0)
    maxima = np.max(matrix, axis=0)
    in_domain = bool(np.all(target >= minima) and np.all(target <= maxima))
    distances = _normalized_distances(matrix, target)

    cv = _select_k_by_leave_one_out(dataset)
    selected_k = cv["selected_k"] if top_k is None else int(top_k)
    if isinstance(top_k, bool) or selected_k < 1 or selected_k >= len(dataset.case_ids):
        raise ValueError("top_k must be between 1 and 19")

    nearest = np.argsort(distances)[:selected_k]
    weights = _inverse_distance_weights(distances, nearest)
    estimates = {}
    for name in (
        *EFFECTIVE_DERIVATIVE_COLUMNS,
        *INTERACTION_COLUMNS,
        *AUXILIARY_GEOMETRY_COLUMNS,
    ):
        values = dataset.values[name][nearest]
        mean = float(np.sum(values * weights))
        spread = float(np.sqrt(np.sum(weights * (values - mean) ** 2)))
        estimates[name] = {
            "weighted_mean": mean,
            "weighted_spread": spread,
            "neighbor_min": float(np.min(values)),
            "neighbor_max": float(np.max(values)),
        }

    source_effective_coefficients = {
        name: estimates[name]["weighted_mean"]
        for name in EFFECTIVE_DERIVATIVE_COLUMNS
    }
    project_enu_coefficients = (
        transform_yoshimura_effective_coefficients_to_project_enu(
            source_effective_coefficients
        )
    )

    nearest_cases = [
        {
            "case_id": dataset.case_ids[index],
            "normalized_distance": float(distances[index]),
            "weight": float(weight),
        }
        for index, weight in zip(nearest, weights)
    ]
    return {
        "status": "in_domain_empirical_prior" if in_domain else "extrapolative_empirical_prior",
        "feature_basis": list(FEATURE_COLUMNS),
        "target_features": {
            name: float(value) for name, value in zip(FEATURE_COLUMNS, target)
        },
        "source_feature_bounds": {
            name: {
                "minimum": float(low),
                "maximum": float(high),
            }
            for name, low, high in zip(FEATURE_COLUMNS, minima, maxima)
        },
        "cross_validation": cv,
        "neighbour_selection": {
            "method": "range-normalized Euclidean distance with inverse-square weights",
            "top_k": selected_k,
            "cases": nearest_cases,
        },
        "source_effective_hull_coefficients": {
            name: estimates[name] for name in EFFECTIVE_DERIVATIVE_COLUMNS
        },
        "project_enu_effective_hull_coefficients": {
            PROJECT_ENU_COEFFICIENT_RENAMES.get(name, name): {
                "weighted_mean": project_enu_coefficients[
                    PROJECT_ENU_COEFFICIENT_RENAMES.get(name, name)
                ],
                "weighted_spread": estimates[name]["weighted_spread"],
                "neighbor_min": min(
                    estimates[name]["neighbor_min"]
                    * PROJECT_ENU_SIGN_FACTORS.get(name, 1.0),
                    estimates[name]["neighbor_max"]
                    * PROJECT_ENU_SIGN_FACTORS.get(name, 1.0),
                ),
                "neighbor_max": max(
                    estimates[name]["neighbor_min"]
                    * PROJECT_ENU_SIGN_FACTORS.get(name, 1.0),
                    estimates[name]["neighbor_max"]
                    * PROJECT_ENU_SIGN_FACTORS.get(name, 1.0),
                ),
            }
            for name in EFFECTIVE_DERIVATIVE_COLUMNS
        },
        "single_screw_single_rudder_interaction_priors": {
            name: estimates[name] for name in INTERACTION_COLUMNS
        },
        "auxiliary_geometry_ratio_priors_not_for_automatic_geometry_design": {
            name: estimates[name] for name in AUXILIARY_GEOMETRY_COLUMNS
        },
        "coordinate_transform": {
            "source_body_axes": "x_forward_y_starboard_positive_z_down_positive_clockwise_yaw",
            "project_body_axes": "x_forward_y_port_positive_z_up_positive_counter_clockwise_yaw",
            "beta_transform": "unchanged_standard_beta_positive_for_port_drift",
            "source_convention_status": (
                "inferred_from_Yasukawa_Yoshimura_2015_standard_method; "
                "Guzelbulut_2025_Equation_3_prints_beta_as_asin_vG_over_U_and "
                "requires_source_author_clarification"
            ),
            "r_yaw_force_transform": (
                "r, lateral force and yaw moment signs are transformed together; "
                "the listed project_enu_effective_hull_coefficients apply those signs"
            ),
        },
        "basis_notes": {
            "X_beta_r_minus_m_y": (
                "source-basis published term; in project ENU the transformed "
                "effective term is X_beta_r_plus_m_y"
            ),
            "X_rr_plus_xG_m_y": "published combined term; not raw X_rr",
            "Y_r_minus_m_x": "published combined term; not raw Y_r",
            "raw_reconstruction": (
                "requires independently supplied m_x', m_y' and x_G/L; use "
                "reconstruct_raw_beta_derivatives"
            ),
        },
        "applicability": {
            "propulsion_architecture": "single_propeller_single_rudder_only",
            "water_domain": "deep_water_empirical_prior_only",
            "target_hull_form": (
                "merchant/full-hull geometry represented by L/B, B/d and Cb"
            ),
            "shallow_water_coefficients_included": False,
            "multi_propeller_or_multi_rudder_transfer_authorized": False,
        },
        "uncertainty_interpretation": (
            "weighted spread and neighbour range describe empirical sample dispersion; "
            "they are not confidence intervals or measurement uncertainty"
        ),
        "limitations": [
            (
                "The public table contains 20 selected anonymized hydrodynamic cases, "
                "not 20 guaranteed independent ship models."
            ),
            (
                "The underlying database is reported as 32 conditions from 30 ships; "
                "the selected subset excludes fishing vessels, ferries, trimmed cases "
                "and twin-propeller ships."
            ),
            (
                "The published added-mass-combined coefficients must not be renamed "
                "as raw derivatives."
            ),
            "No target-specific PMM, CFD or free-running validation is implied.",
            "The table does not identify the target ship's propulsion/rudder architecture.",
        ],
    }
