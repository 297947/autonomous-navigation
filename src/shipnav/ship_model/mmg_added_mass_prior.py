"""Provisional added-mass priors digitized from Motora's open empirical charts.

The chart readings are deliberately stored as broad engineering ranges. They
are not closed-form regressions, confidence intervals or target measurements.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Any


@dataclass(frozen=True)
class MotoraChartReading:
    """Central value and broad chart-reading interval for one nondimensional ratio."""

    central: float
    minimum: float
    maximum: float
    source_locator: str


DEFAULT_MOTORA_READINGS = {
    "m_x_over_m": MotoraChartReading(
        central=0.05,
        minimum=0.04,
        maximum=0.06,
        source_locator="Motora_1960_Part_2_Figure_7",
    ),
    "m_y_over_m": MotoraChartReading(
        central=0.80,
        minimum=0.70,
        maximum=0.90,
        source_locator="Motora_1960_Part_3_Figure_9",
    ),
    "kappa_z1_over_lpp": MotoraChartReading(
        central=0.185,
        minimum=0.17,
        maximum=0.20,
        source_locator="Motora_1959_Part_1_Figure_13",
    ),
}

DEFAULT_KZZ_OVER_LPP = {
    "central": 0.25,
    "minimum": 0.24,
    "maximum": 0.26,
    "source_basis": "cross_reference_N7_and_M1102_published_particulars",
}


def _positive(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} must be finite and positive")
    return result


def _validate_reading(name: str, reading: MotoraChartReading) -> None:
    if not (
        0.0 < reading.minimum <= reading.central <= reading.maximum
    ):
        raise ValueError(f"{name} must satisfy 0 < min <= central <= max")
    if not reading.source_locator:
        raise ValueError(f"{name}.source_locator must be non-empty")


def estimate_motora_added_mass_prior(
    lpp_m: float,
    breadth_m: float,
    draft_m: float,
    block_coefficient: float,
    displacement_mass_kg: float,
    water_density_kg_m3: float,
    x_g_over_lpp_range: tuple[float, float] = (-0.01, 0.035),
    readings: dict[str, MotoraChartReading] | None = None,
    kzz_over_lpp: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Estimate added-mass ratios and standard MMG nondimensional coefficients.

    Motora's charts provide m_x/m, m_y/m and the added yaw radius kappa_z/L.
    The mass normalization is m' = m / (0.5 rho L^2 d) = 2 Delta/(L^2 d).
    Added-mass coefficients are then m_x'=(m_x/m)m', m_y'=(m_y/m)m',
    and J_z'=m'(kappa_z/L)^2.

    The yaw radius of gyration k_zz/L is not supplied by the Motora yaw-added-
    inertia chart; it is kept as a separate N7/M1102 cross-reference bracket.
    """
    length = _positive(lpp_m, "lpp_m")
    breadth = _positive(breadth_m, "breadth_m")
    draft = _positive(draft_m, "draft_m")
    cb = _positive(block_coefficient, "block_coefficient")
    mass = _positive(displacement_mass_kg, "displacement_mass_kg")
    density = _positive(water_density_kg_m3, "water_density_kg_m3")

    if not 0.4 <= cb <= 0.9:
        raise ValueError("Cb is outside the Motora chart domain [0.4, 0.9]")
    if not 4.0 <= length / breadth <= 11.0:
        raise ValueError("L/B is outside the Motora chart domain [4, 11]")
    if not 0.25 <= draft / breadth <= 0.60:
        raise ValueError("d/B is outside the Motora chart domain [0.25, 0.60]")

    xg_min = float(x_g_over_lpp_range[0])
    xg_max = float(x_g_over_lpp_range[1])
    if not isfinite(xg_min) or not isfinite(xg_max) or xg_min > xg_max:
        raise ValueError("x_g_over_lpp_range must be a finite ordered pair")

    chart = readings or DEFAULT_MOTORA_READINGS
    for name in (
        "m_x_over_m",
        "m_y_over_m",
        "kappa_z1_over_lpp",
    ):
        if name not in chart:
            raise ValueError(f"missing Motora chart reading: {name}")
        _validate_reading(name, chart[name])

    gyration = kzz_over_lpp or DEFAULT_KZZ_OVER_LPP
    kzz_min = _positive(gyration.get("minimum"), "kzz_over_lpp.minimum")
    kzz_central = _positive(gyration.get("central"), "kzz_over_lpp.central")
    kzz_max = _positive(gyration.get("maximum"), "kzz_over_lpp.maximum")
    if not kzz_min <= kzz_central <= kzz_max:
        raise ValueError("kzz_over_lpp must satisfy min <= central <= max")

    volume = mass / density
    geometric_volume = length * breadth * draft
    derived_cb = volume / geometric_volume
    if abs(derived_cb - cb) > 0.02:
        raise ValueError(
            "supplied Cb is inconsistent with displacement mass, density and geometry"
        )

    mass_prime = 2.0 * volume / (length**2 * draft)
    mx = chart["m_x_over_m"]
    my = chart["m_y_over_m"]
    kappa = chart["kappa_z1_over_lpp"]

    mx_prime = {
        "central": mx.central * mass_prime,
        "minimum": mx.minimum * mass_prime,
        "maximum": mx.maximum * mass_prime,
    }
    my_prime = {
        "central": my.central * mass_prime,
        "minimum": my.minimum * mass_prime,
        "maximum": my.maximum * mass_prime,
    }
    jz_prime = {
        "central": mass_prime * kappa.central**2,
        "minimum": mass_prime * kappa.minimum**2,
        "maximum": mass_prime * kappa.maximum**2,
    }
    izg_prime = {
        "central": mass_prime * kzz_central**2,
        "minimum": mass_prime * kzz_min**2,
        "maximum": mass_prime * kzz_max**2,
    }
    jz_over_izg = {
        "central": (kappa.central / kzz_central) ** 2,
        "minimum": (kappa.minimum / kzz_max) ** 2,
        "maximum": (kappa.maximum / kzz_min) ** 2,
    }

    return {
        "status": "motora_chart_based_added_mass_prior",
        "geometry": {
            "Lpp_m": length,
            "B_m": breadth,
            "draft_m": draft,
            "L_over_B": length / breadth,
            "d_over_B": draft / breadth,
            "Cb": cb,
            "displacement_mass_kg": mass,
            "water_density_kg_m3": density,
            "displacement_volume_m3": volume,
        },
        "nondimensional_mass_scale": {
            "m_prime": mass_prime,
            "formula": "2 * displacement_volume / (Lpp^2 * draft)",
        },
        "mass_ratio_chart_readings": {
            "m_x_over_m": {
                "central": mx.central,
                "minimum": mx.minimum,
                "maximum": mx.maximum,
                "source_locator": mx.source_locator,
            },
            "m_y_over_m": {
                "central": my.central,
                "minimum": my.minimum,
                "maximum": my.maximum,
                "source_locator": my.source_locator,
            },
            "kappa_z1_over_lpp": {
                "central": kappa.central,
                "minimum": kappa.minimum,
                "maximum": kappa.maximum,
                "source_locator": kappa.source_locator,
            },
        },
        "nondimensional_added_mass_coefficients": {
            "m_x_prime": mx_prime,
            "m_y_prime": my_prime,
            "J_z_prime": jz_prime,
            "I_zG_prime": izg_prime,
            "J_z_over_I_zG": jz_over_izg,
        },
        "yaw_gyration_prior": {
            **gyration,
            "status": "separate_N7_M1102_cross_reference_not_Motora_chart_output",
        },
        "x_G_over_Lpp_sensitivity_range": {
            "minimum": xg_min,
            "maximum": xg_max,
            "status": "unresolved_sign_and_reference_point_sensitivity",
        },
        "chart_domain_check": {
            "Cb": "within_Motora_chart_domain",
            "L_over_B": "within_Motora_chart_domain",
            "d_over_B": "within_Motora_chart_domain",
        },
        "uncertainty_interpretation": (
            "Ranges are conservative manual chart-reading brackets and cross-reference "
            "sensitivities, not statistical confidence intervals."
        ),
        "limitations": [
            "Motora chart readings are approximate digitizations of published graphs.",
            (
                "The charts describe conventional ship forms; unusual hulls "
                "require captive tests or CFD."
            ),
            "Added mass is not the same as hull hydrodynamic derivatives.",
            "These priors do not establish target-vessel mass properties or physical validation.",
        ],
    }
