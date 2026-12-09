"""Least-squares identification of 3-DOF MMG hull derivatives from hull-force samples.

Input forces must already be isolated from propeller/rudder contributions and
nondimensionalized using the declared MMG force and moment scales. This module
does not infer appendage forces or certify a target-vessel model.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import asin, degrees, hypot, isfinite
from typing import Any, Literal

import numpy as np

DerivativeBasis = Literal["vprime", "beta"]


@dataclass(frozen=True)
class HullForceSamples:
    """Nondimensional hull-force observations at midship lateral velocity."""

    surge_mps: np.ndarray
    sway_midship_mps: np.ndarray
    yaw_rate_radps: np.ndarray
    x_h_prime: np.ndarray
    y_h_prime: np.ndarray
    n_h_prime: np.ndarray


def _as_finite_vector(value: Any, name: str) -> np.ndarray:
    vector = np.asarray(value, dtype=float)
    if vector.ndim != 1:
        raise ValueError(f"{name} must be a one-dimensional vector")
    if not np.all(np.isfinite(vector)):
        raise ValueError(f"{name} contains non-finite values")
    return vector


def _basis_names(basis: DerivativeBasis) -> tuple[list[str], list[str], list[str]]:
    if basis == "vprime":
        return (
            ["X_vv_dash", "X_vr_dash", "X_rr_dash", "X_vvvv_dash"],
            [
                "Y_v_dash",
                "Y_r_dash",
                "Y_vvv_dash",
                "Y_vvr_dash",
                "Y_vrr_dash",
                "Y_rrr_dash",
            ],
            [
                "N_v_dash",
                "N_r_dash",
                "N_vvv_dash",
                "N_vvr_dash",
                "N_vrr_dash",
                "N_rrr_dash",
            ],
        )
    if basis == "beta":
        return (
            [
                "X_beta_beta_dash",
                "X_beta_r_dash",
                "X_rr_dash",
                "X_beta_beta_beta_beta_dash",
            ],
            [
                "Y_beta_dash",
                "Y_r_dash",
                "Y_beta_beta_beta_dash",
                "Y_beta_beta_r_dash",
                "Y_beta_rr_dash",
                "Y_rrr_dash",
            ],
            [
                "N_beta_dash",
                "N_r_dash",
                "N_beta_beta_beta_dash",
                "N_beta_beta_r_dash",
                "N_beta_rr_dash",
                "N_rrr_dash",
            ],
        )
    raise ValueError("basis must be 'vprime' or 'beta'")


def _fit_equation(
    design: np.ndarray,
    observed: np.ndarray,
    term_names: list[str],
) -> dict[str, Any]:
    coefficients, _, rank, singular_values = np.linalg.lstsq(
        design,
        observed,
        rcond=None,
    )
    fitted = design @ coefficients
    residual = observed - fitted
    degrees_of_freedom = max(0, observed.size - int(rank))
    rmse = float(np.sqrt(np.mean(residual**2)))
    condition_number = (
        float(np.linalg.cond(design))
        if rank == design.shape[1]
        else float("inf")
    )
    standard_errors: dict[str, float | None] = {
        name: None for name in term_names
    }
    if rank == design.shape[1] and degrees_of_freedom > 0:
        variance = float(np.dot(residual, residual) / degrees_of_freedom)
        covariance = variance * np.linalg.inv(design.T @ design)
        standard_errors = {
            name: float(np.sqrt(max(0.0, covariance[index, index])))
            for index, name in enumerate(term_names)
        }
    return {
        "coefficients": {
            name: float(value) for name, value in zip(term_names, coefficients)
        },
        "rank": int(rank),
        "terms": int(design.shape[1]),
        "full_rank": bool(rank == design.shape[1]),
        "condition_number": condition_number,
        "rmse": rmse,
        "standard_errors": standard_errors,
        "singular_values": [float(value) for value in singular_values],
    }


def identify_mmg_hull_derivatives(
    samples: HullForceSamples,
    lpp_m: float,
    basis: DerivativeBasis = "vprime",
    minimum_samples: int = 30,
    maximum_condition_number: float = 1.0e8,
) -> dict[str, Any]:
    """Identify hull derivatives from force-separated, nondimensional samples.

    The longitudinal equation includes a constant intercept:
        X_H' = -R_0' + polynomial_terms
    The returned R_0_dash is therefore the negative of the fitted intercept.
    Preserve the fitted intercept separately because source sign conventions
    differ between publications.
    """
    if basis not in ("vprime", "beta"):
        raise ValueError("basis must be 'vprime' or 'beta'")
    if isinstance(minimum_samples, bool) or minimum_samples < 1:
        raise ValueError("minimum_samples must be a positive integer")
    if not isfinite(float(lpp_m)) or float(lpp_m) <= 0.0:
        raise ValueError("lpp_m must be finite and positive")
    if not isfinite(float(maximum_condition_number)) or maximum_condition_number <= 1.0:
        raise ValueError("maximum_condition_number must be finite and greater than 1")

    arrays = {
        "surge_mps": _as_finite_vector(samples.surge_mps, "surge_mps"),
        "sway_midship_mps": _as_finite_vector(
            samples.sway_midship_mps, "sway_midship_mps"
        ),
        "yaw_rate_radps": _as_finite_vector(
            samples.yaw_rate_radps, "yaw_rate_radps"
        ),
        "x_h_prime": _as_finite_vector(samples.x_h_prime, "x_h_prime"),
        "y_h_prime": _as_finite_vector(samples.y_h_prime, "y_h_prime"),
        "n_h_prime": _as_finite_vector(samples.n_h_prime, "n_h_prime"),
    }
    lengths = {value.size for value in arrays.values()}
    if len(lengths) != 1:
        raise ValueError("all sample vectors must have equal length")
    count = lengths.pop()
    if count < minimum_samples:
        raise ValueError(
            f"at least {minimum_samples} samples are required; received {count}"
        )

    surge = arrays["surge_mps"]
    sway = arrays["sway_midship_mps"]
    yaw_rate = arrays["yaw_rate_radps"]
    speed = np.hypot(surge, sway)
    if np.any(speed <= 1.0e-6):
        raise ValueError("samples contain near-zero resultant speed")

    vprime = sway / speed
    rprime = yaw_rate * float(lpp_m) / speed
    beta = np.arcsin(np.clip(vprime, -1.0, 1.0))
    lateral_basis = vprime if basis == "vprime" else beta

    x_names, y_names, n_names = _basis_names(basis)
    x_design = np.column_stack(
        (
            np.ones(count),
            lateral_basis**2,
            lateral_basis * rprime,
            rprime**2,
            lateral_basis**4,
        )
    )
    y_design = np.column_stack(
        (
            lateral_basis,
            rprime,
            lateral_basis**3,
            lateral_basis**2 * rprime,
            lateral_basis * rprime**2,
            rprime**3,
        )
    )
    n_design = y_design.copy()

    x_fit = _fit_equation(
        x_design,
        arrays["x_h_prime"],
        ["x_intercept_dash", *x_names],
    )
    y_fit = _fit_equation(y_design, arrays["y_h_prime"], y_names)
    n_fit = _fit_equation(n_design, arrays["n_h_prime"], n_names)

    coefficient_values = {
        **x_fit["coefficients"],
        **y_fit["coefficients"],
        **n_fit["coefficients"],
    }
    coefficient_values["R0_dash"] = -coefficient_values["x_intercept_dash"]

    equations = {"X": x_fit, "Y": y_fit, "N": n_fit}
    full_rank = all(item["full_rank"] for item in equations.values())
    well_conditioned = all(
        item["condition_number"] <= maximum_condition_number
        for item in equations.values()
    )
    status = (
        "identified"
        if full_rank and well_conditioned
        else "insufficient_excitation_or_ill_conditioned"
    )

    beta_deg = np.degrees(beta)
    quadrant_coverage = {
        "beta_positive_r_positive": int(np.sum((beta > 0.0) & (rprime > 0.0))),
        "beta_positive_r_negative": int(np.sum((beta > 0.0) & (rprime < 0.0))),
        "beta_negative_r_positive": int(np.sum((beta < 0.0) & (rprime > 0.0))),
        "beta_negative_r_negative": int(np.sum((beta < 0.0) & (rprime < 0.0))),
    }
    return {
        "status": status,
        "basis": basis,
        "sample_count": int(count),
        "lpp_m": float(lpp_m),
        "coefficients": coefficient_values,
        "equation_fits": equations,
        "excitation_coverage": {
            "beta_min_deg": float(np.min(beta_deg)),
            "beta_max_deg": float(np.max(beta_deg)),
            "max_abs_r_prime": float(np.max(np.abs(rprime))),
            "quadrant_sample_counts": quadrant_coverage,
        },
        "acceptance": {
            "all_equations_full_rank": full_rank,
            "all_equations_below_condition_limit": well_conditioned,
            "maximum_condition_number": float(maximum_condition_number),
            "identified_parameters_authorized_for_target_config": False,
        },
        "limitations": [
            "Hull forces must be isolated from propeller and rudder forces before fitting.",
            "Force and moment inputs must already be nondimensionalized consistently.",
            "This identifies a polynomial coefficient set, not its physical validity.",
            "A full-rank numerical fit does not replace independent manoeuvring validation.",
        ],
    }
