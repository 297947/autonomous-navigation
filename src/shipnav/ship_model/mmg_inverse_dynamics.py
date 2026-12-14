"""Recover MMG hull-force residuals from manoeuvring time histories.

This module requires measured/identified mass properties and appendage forces.
It does not estimate propeller or rudder forces. All force components use body
axes x-forward, y-port and positive yaw to port.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Any, Literal

import numpy as np

from shipnav.ship_model.mmg_hull_identification import HullForceSamples

SwayReference = Literal["midship", "cg"]


@dataclass(frozen=True)
class MMGMassProperties:
    """Rigid-body and added-mass properties for one loading condition."""

    mass_kg: float
    added_mass_x_kg: float
    added_mass_y_kg: float
    inertia_zg_kgm2: float
    added_inertia_z_kgm2: float
    x_g_m: float


@dataclass(frozen=True)
class AppendageForceSamples:
    """Known propeller/rudder forces in the declared body-axis convention."""

    x_prop_n: np.ndarray
    y_prop_n: np.ndarray
    n_prop_nm: np.ndarray
    x_rudder_n: np.ndarray
    y_rudder_n: np.ndarray
    n_rudder_nm: np.ndarray


@dataclass(frozen=True)
class InverseDynamicsResult:
    """Recovered hull-force samples and inverse-dynamics diagnostics."""

    hull_force_samples: HullForceSamples
    diagnostics: dict[str, Any]


def _vector(value: Any, name: str) -> np.ndarray:
    result = np.asarray(value, dtype=float)
    if result.ndim != 1:
        raise ValueError(f"{name} must be one-dimensional")
    if not np.all(np.isfinite(result)):
        raise ValueError(f"{name} must contain only finite values")
    return result


def _positive(value: float, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} must be finite and positive")
    return result


def recover_hull_force_samples(
    time_s: Any,
    surge_mps: Any,
    sway_mps: Any,
    yaw_rate_radps: Any,
    appendage_forces: AppendageForceSamples,
    mass_properties: MMGMassProperties,
    lpp_m: float,
    draft_m: float,
    water_density_kg_m3: float,
    sway_reference: SwayReference = "midship",
) -> InverseDynamicsResult:
    """Recover nondimensional hull-force residuals using 3-DOF MMG inverse dynamics.

    If sway_reference is "cg", the measured CG sway is converted to midship sway
    using v_m = v_G - x_G*r before differentiating. Time derivatives use
    numpy.gradient on the supplied time stamps; noisy trial channels should be
    filtered and the filter/uncertainty documented before calling this function.
    """
    if sway_reference not in ("midship", "cg"):
        raise ValueError("sway_reference must be 'midship' or 'cg'")

    time = _vector(time_s, "time_s")
    surge = _vector(surge_mps, "surge_mps")
    sway_input = _vector(sway_mps, "sway_mps")
    yaw_rate = _vector(yaw_rate_radps, "yaw_rate_radps")
    appendage = {
        "x_prop_n": _vector(appendage_forces.x_prop_n, "x_prop_n"),
        "y_prop_n": _vector(appendage_forces.y_prop_n, "y_prop_n"),
        "n_prop_nm": _vector(appendage_forces.n_prop_nm, "n_prop_nm"),
        "x_rudder_n": _vector(appendage_forces.x_rudder_n, "x_rudder_n"),
        "y_rudder_n": _vector(appendage_forces.y_rudder_n, "y_rudder_n"),
        "n_rudder_nm": _vector(appendage_forces.n_rudder_nm, "n_rudder_nm"),
    }
    all_lengths = {
        time.size,
        surge.size,
        sway_input.size,
        yaw_rate.size,
        *(item.size for item in appendage.values()),
    }
    if len(all_lengths) != 1:
        raise ValueError("time, velocity and appendage-force vectors must have equal length")
    count = time.size
    if count < 3:
        raise ValueError("at least three time samples are required")
    if np.any(np.diff(time) <= 0.0):
        raise ValueError("time_s must be strictly increasing")

    mass = _positive(mass_properties.mass_kg, "mass_kg")
    added_x = _positive(
        mass_properties.added_mass_x_kg, "added_mass_x_kg"
    )
    added_y = _positive(
        mass_properties.added_mass_y_kg, "added_mass_y_kg"
    )
    inertia = _positive(
        mass_properties.inertia_zg_kgm2, "inertia_zg_kgm2"
    )
    added_inertia = _positive(
        mass_properties.added_inertia_z_kgm2, "added_inertia_z_kgm2"
    )
    x_g = float(mass_properties.x_g_m)
    if not isfinite(x_g):
        raise ValueError("x_g_m must be finite")
    length = _positive(lpp_m, "lpp_m")
    draft = _positive(draft_m, "draft_m")
    density = _positive(water_density_kg_m3, "water_density_kg_m3")

    sway_midship = (
        sway_input - x_g * yaw_rate
        if sway_reference == "cg"
        else sway_input.copy()
    )
    speed = np.hypot(surge, sway_midship)
    if np.any(speed <= 1.0e-6):
        raise ValueError("time history contains near-zero resultant speed")

    surge_dot = np.gradient(surge, time, edge_order=2)
    sway_dot = np.gradient(sway_midship, time, edge_order=2)
    yaw_dot = np.gradient(yaw_rate, time, edge_order=2)

    total_x = (
        (mass + added_x) * surge_dot
        - (mass + added_y) * sway_midship * yaw_rate
        - x_g * mass * yaw_rate**2
    )
    total_y = (
        (mass + added_y) * sway_dot
        + (mass + added_x) * surge * yaw_rate
        + x_g * mass * yaw_dot
    )
    total_n = (
        (inertia + x_g**2 * mass + added_inertia) * yaw_dot
        + x_g * mass * (sway_dot + surge * yaw_rate)
    )

    hull_x = total_x - appendage["x_prop_n"] - appendage["x_rudder_n"]
    hull_y = total_y - appendage["y_prop_n"] - appendage["y_rudder_n"]
    hull_n = total_n - appendage["n_prop_nm"] - appendage["n_rudder_nm"]

    force_scale = 0.5 * density * length * draft * speed**2
    moment_scale = force_scale * length
    x_h_prime = hull_x / force_scale
    y_h_prime = hull_y / force_scale
    n_h_prime = hull_n / moment_scale

    samples = HullForceSamples(
        surge_mps=surge,
        sway_midship_mps=sway_midship,
        yaw_rate_radps=yaw_rate,
        x_h_prime=x_h_prime,
        y_h_prime=y_h_prime,
        n_h_prime=n_h_prime,
    )
    return InverseDynamicsResult(
        hull_force_samples=samples,
        diagnostics={
            "sample_count": int(count),
            "sway_reference_input": sway_reference,
            "sway_reference_output": "midship",
            "derivative_method": "numpy_gradient_nonuniform_time",
            "time_step_min_s": float(np.min(np.diff(time))),
            "time_step_max_s": float(np.max(np.diff(time))),
            "speed_min_mps": float(np.min(speed)),
            "speed_max_mps": float(np.max(speed)),
            "force_scale_min_n": float(np.min(force_scale)),
            "force_scale_max_n": float(np.max(force_scale)),
            "mass_properties": {
                "mass_kg": mass,
                "added_mass_x_kg": added_x,
                "added_mass_y_kg": added_y,
                "inertia_zg_kgm2": inertia,
                "added_inertia_z_kgm2": added_inertia,
                "x_g_m": x_g,
            },
            "limitations": [
                "Appendage forces are inputs and must be independently measured or modelled.",
                (
                    "Numerical differentiation amplifies sensor noise; filtering "
                    "and uncertainty analysis are required."
                ),
                "This is inverse-dynamics force separation, not an MMG coefficient fit.",
            ],
        },
    )
