"""Wageningen B-series open-water propeller polynomials at Re=2e6.

The 39-term KT and 47-term KQ regressions are transcribed from the public
WageningData.txt distributed with cybergalactic/MSS. The source data identify
the Oosterveld & van Oossanen (1975) B-series polynomial fit at Re=2e6.

This module provides a preliminary propeller-family model. It does not identify
the target propeller geometry, shaft RPM, full-scale Reynolds correction,
cavitation margin, or propeller-hull interaction.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass
from math import isfinite, pi
from pathlib import Path
from typing import Any

from shipnav.ship_model.propeller_open_water import OpenWaterPolynomial

DEFAULT_COEFFICIENT_FILE = Path(
    "data/empirical_priors/wageningen_b_series_re2e6.csv"
)
DEFAULT_REYNOLDS_NUMBER = 2.0e6
DEFAULT_J_DOMAIN = (0.1, 1.5)


@dataclass(frozen=True)
class WageningenPolynomialTerm:
    """One term C * J^s * (P/D)^t * (AE/A0)^u * Z^v."""

    coefficient: float
    j_power: int
    pd_power: int
    ear_power: int
    blade_power: int


@dataclass(frozen=True)
class WageningenBSeriesCoefficientSet:
    """Published Wageningen B-series KT/KQ polynomial terms."""

    kt_terms: tuple[WageningenPolynomialTerm, ...]
    kq_terms: tuple[WageningenPolynomialTerm, ...]
    source_file: str
    reynolds_number: float = DEFAULT_REYNOLDS_NUMBER

    def validate(self) -> None:
        if len(self.kt_terms) != 39:
            raise ValueError(
                f"Wageningen KT regression requires 39 terms; got {len(self.kt_terms)}"
            )
        if len(self.kq_terms) != 47:
            raise ValueError(
                f"Wageningen KQ regression requires 47 terms; got {len(self.kq_terms)}"
            )
        if not isfinite(self.reynolds_number) or self.reynolds_number <= 0.0:
            raise ValueError("reference Reynolds number must be finite and positive")


@dataclass(frozen=True)
class WageningenBSeriesGeometry:
    """A candidate B-series propeller geometry, not a target-vessel selection."""

    blade_count: int
    pitch_diameter_ratio: float
    expanded_area_ratio: float

    def validate(self) -> None:
        if isinstance(self.blade_count, bool) or not isinstance(self.blade_count, int):
            raise ValueError("blade_count must be an integer")
        if not 2 <= self.blade_count <= 7:
            raise ValueError("Wageningen B-series blade_count must be between 2 and 7")
        _range(
            self.pitch_diameter_ratio,
            0.5,
            1.4,
            "pitch_diameter_ratio",
        )
        _range(
            self.expanded_area_ratio,
            0.3,
            1.05,
            "expanded_area_ratio",
        )


@dataclass(frozen=True)
class WageningenOpenWaterPoint:
    """B-series open-water coefficients and efficiency at one advance ratio."""

    advance_ratio: float
    kt: float
    kq: float
    efficiency: float | None
    loaded_ahead_condition: bool
    scale_basis: str = "model_reference_Re_2e6"


@dataclass(frozen=True)
class ITTC1978PropellerCorrection:
    """Full-scale section-drag correction for one B-series propeller."""

    chord_at_075R_m: float
    thickness_to_chord_ratio: float
    drag_coefficient_increment: float
    delta_kt: float
    delta_kq: float
    blade_roughness_m: float


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _range(value: Any, lower: float, upper: float, name: str) -> float:
    result = _finite(value, name)
    if not lower <= result <= upper:
        raise ValueError(f"{name} must be in [{lower}, {upper}]")
    return result


def load_wageningen_b_series_coefficients(
    path: Path = DEFAULT_COEFFICIENT_FILE,
) -> WageningenBSeriesCoefficientSet:
    """Load the 39-term KT and 47-term KQ coefficient table."""
    terms: dict[str, list[WageningenPolynomialTerm]] = {"KT": [], "KQ": []}
    required = (
        "coefficient_kind",
        "coefficient",
        "j_power",
        "pd_power",
        "ear_power",
        "blade_power",
    )
    with path.open("r", encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None:
            raise ValueError("Wageningen coefficient CSV header is required")
        missing = sorted(set(required) - set(reader.fieldnames))
        if missing:
            raise ValueError(f"Wageningen coefficient CSV missing columns: {missing}")
        for row_number, row in enumerate(reader, start=2):
            kind = row["coefficient_kind"].strip().upper()
            if kind not in terms:
                raise ValueError(
                    f"row {row_number}: coefficient_kind must be KT or KQ"
                )
            try:
                coefficient = float(row["coefficient"])
                powers = tuple(
                    int(row[name])
                    for name in ("j_power", "pd_power", "ear_power", "blade_power")
                )
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"row {row_number}: invalid coefficient or polynomial power"
                ) from exc
            if not isfinite(coefficient) or any(power < 0 for power in powers):
                raise ValueError(f"row {row_number}: invalid polynomial term")
            terms[kind].append(
                WageningenPolynomialTerm(coefficient, *powers)
            )

    result = WageningenBSeriesCoefficientSet(
        kt_terms=tuple(terms["KT"]),
        kq_terms=tuple(terms["KQ"]),
        source_file=str(path),
    )
    result.validate()
    return result


def _evaluate_terms(
    terms: tuple[WageningenPolynomialTerm, ...],
    advance_ratio: float,
    geometry: WageningenBSeriesGeometry,
) -> float:
    j = advance_ratio
    pd = geometry.pitch_diameter_ratio
    ear = geometry.expanded_area_ratio
    blades = float(geometry.blade_count)
    return sum(
        term.coefficient
        * j**term.j_power
        * pd**term.pd_power
        * ear**term.ear_power
        * blades**term.blade_power
        for term in terms
    )


def evaluate_wageningen_b_series(
    advance_ratio: float,
    geometry: WageningenBSeriesGeometry,
    coefficients: WageningenBSeriesCoefficientSet | None = None,
    j_domain: tuple[float, float] = DEFAULT_J_DOMAIN,
) -> WageningenOpenWaterPoint:
    """Evaluate KT, KQ and open-water efficiency at Re=2e6 reference conditions."""
    geometry.validate()
    data = coefficients or load_wageningen_b_series_coefficients()
    data.validate()
    j_min, j_max = float(j_domain[0]), float(j_domain[1])
    if (
        not isfinite(j_min)
        or not isfinite(j_max)
        or j_min >= j_max
        or j_min < DEFAULT_J_DOMAIN[0]
        or j_max > DEFAULT_J_DOMAIN[1]
    ):
        raise ValueError(
            f"j_domain must be an increasing interval inside {DEFAULT_J_DOMAIN}"
        )
    j = _range(advance_ratio, j_min, j_max, "advance_ratio")
    kt = _evaluate_terms(data.kt_terms, j, geometry)
    kq = _evaluate_terms(data.kq_terms, j, geometry)
    efficiency = (
        j * kt / (2.0 * pi * kq)
        if kt > 0.0 and kq > 0.0
        else None
    )
    return WageningenOpenWaterPoint(
        advance_ratio=j,
        kt=kt,
        kq=kq,
        efficiency=efficiency,
        loaded_ahead_condition=kt > 0.0 and kq > 0.0,
    )


def _j_polynomial_coefficients(
    terms: tuple[WageningenPolynomialTerm, ...],
    geometry: WageningenBSeriesGeometry,
) -> tuple[float, ...]:
    degree = max(term.j_power for term in terms)
    coefficients = [0.0] * (degree + 1)
    pd = geometry.pitch_diameter_ratio
    ear = geometry.expanded_area_ratio
    blades = float(geometry.blade_count)
    for term in terms:
        coefficients[term.j_power] += (
            term.coefficient
            * pd**term.pd_power
            * ear**term.ear_power
            * blades**term.blade_power
        )
    return tuple(coefficients)




def evaluate_ittc_1978_propeller_correction(
    geometry: WageningenBSeriesGeometry,
    diameter_m: float,
    blade_roughness_m: float = 30.0e-6,
) -> ITTC1978PropellerCorrection:
    """Calculate the ITTC-1978 full-scale B-series section-drag correction.

    Source: Holtrop & Mennen (1982), as transcribed in the public Engineering
    Bible B-series formula sheet (updated 2026-11). The 30 micrometre blade
    roughness is the source default, not a measured target-propeller value.
    """
    geometry.validate()
    diameter = _finite(diameter_m, "diameter_m")
    roughness = _finite(blade_roughness_m, "blade_roughness_m")
    if diameter <= 0.0 or roughness <= 0.0:
        raise ValueError("diameter and blade roughness must be positive")

    blades = float(geometry.blade_count)
    pd = geometry.pitch_diameter_ratio
    ear = geometry.expanded_area_ratio
    chord = 2.073 * ear * diameter / blades
    thickness_ratio = (0.0185 - 0.00125 * blades) * diameter / chord
    log_argument = chord / roughness
    if log_argument <= 0.0:
        raise ValueError("chord/roughness ratio must be positive")
    drag_base = 1.89 + 1.62 * __import__("math").log10(log_argument)
    if drag_base <= 0.0:
        raise ValueError("ITTC-1978 drag correction logarithm is outside its domain")
    delta_cd = (2.0 + 4.0 * thickness_ratio) * (
        0.003605 - drag_base**-2.5
    )
    delta_kt = 0.3 * delta_cd * pd * chord * blades / diameter
    delta_kq = -0.25 * delta_cd * chord * blades / diameter
    return ITTC1978PropellerCorrection(
        chord_at_075R_m=chord,
        thickness_to_chord_ratio=thickness_ratio,
        drag_coefficient_increment=delta_cd,
        delta_kt=delta_kt,
        delta_kq=delta_kq,
        blade_roughness_m=roughness,
    )


def evaluate_wageningen_b_series_full_scale(
    advance_ratio: float,
    geometry: WageningenBSeriesGeometry,
    diameter_m: float,
    coefficients: WageningenBSeriesCoefficientSet | None = None,
    blade_roughness_m: float = 30.0e-6,
    j_domain: tuple[float, float] = DEFAULT_J_DOMAIN,
) -> tuple[WageningenOpenWaterPoint, ITTC1978PropellerCorrection]:
    """Evaluate the B-series curve with the explicit ITTC-1978 full-scale correction."""
    base = evaluate_wageningen_b_series(
        advance_ratio,
        geometry,
        coefficients=coefficients,
        j_domain=j_domain,
    )
    correction = evaluate_ittc_1978_propeller_correction(
        geometry,
        diameter_m=diameter_m,
        blade_roughness_m=blade_roughness_m,
    )
    kt = base.kt + correction.delta_kt
    kq = base.kq + correction.delta_kq
    efficiency = (
        base.advance_ratio * kt / (2.0 * pi * kq)
        if kt > 0.0 and kq > 0.0
        else None
    )
    return (
        WageningenOpenWaterPoint(
            advance_ratio=base.advance_ratio,
            kt=kt,
            kq=kq,
            efficiency=efficiency,
            loaded_ahead_condition=kt > 0.0 and kq > 0.0,
            scale_basis="full_scale_ittc_1978_section_drag_corrected",
        ),
        correction,
    )


def build_open_water_polynomial(
    geometry: WageningenBSeriesGeometry,
    coefficients: WageningenBSeriesCoefficientSet | None = None,
    j_min: float = DEFAULT_J_DOMAIN[0],
    j_max: float = DEFAULT_J_DOMAIN[1],
    diameter_m: float | None = None,
    apply_full_scale_correction: bool = False,
    blade_roughness_m: float = 30.0e-6,
) -> OpenWaterPolynomial:
    """Create the exact cubic-in-J curve accepted by the generic MMG backend.

    Since P/D, EAR and Z are fixed, collecting the published multivariate terms
    by J power gives an exact polynomial in J; no curve-fitting approximation is
    introduced.
    """
    geometry.validate()
    data = coefficients or load_wageningen_b_series_coefficients()
    data.validate()
    if not DEFAULT_J_DOMAIN[0] <= j_min < j_max <= DEFAULT_J_DOMAIN[1]:
        raise ValueError(
            f"open-water J domain must lie inside {DEFAULT_J_DOMAIN}"
        )
    kt_coefficients = list(_j_polynomial_coefficients(data.kt_terms, geometry))
    kq_coefficients = list(_j_polynomial_coefficients(data.kq_terms, geometry))
    scale_label = "Re2e6"
    if apply_full_scale_correction:
        if diameter_m is None:
            raise ValueError("diameter_m is required for full-scale correction")
        correction = evaluate_ittc_1978_propeller_correction(
            geometry,
            diameter_m=diameter_m,
            blade_roughness_m=blade_roughness_m,
        )
        kt_coefficients[0] += correction.delta_kt
        kq_coefficients[0] += correction.delta_kq
        scale_label = f"ITTC78_D{diameter_m:.3f}_kp{blade_roughness_m:.6g}"
    curve_id = (
        f"Wageningen_B{geometry.blade_count}_"
        f"EAR{geometry.expanded_area_ratio:.3f}_"
        f"PD{geometry.pitch_diameter_ratio:.3f}_{scale_label}"
    )
    curve = OpenWaterPolynomial(
        kt_coefficients=tuple(kt_coefficients),
        kq_coefficients=tuple(kq_coefficients),
        j_min=float(j_min),
        j_max=float(j_max),
        curve_id=curve_id,
    )
    curve.validate()
    return curve


def evaluate_open_water_efficiency(
    kt: float,
    kq: float,
    advance_ratio: float,
) -> float:
    """Calculate eta0=J*KT/(2*pi*KQ) for a positive-thrust, positive-torque point."""
    thrust_coefficient = _finite(kt, "kt")
    torque_coefficient = _finite(kq, "kq")
    j = _finite(advance_ratio, "advance_ratio")
    if thrust_coefficient <= 0.0 or torque_coefficient <= 0.0 or j <= 0.0:
        raise ValueError("positive KT, KQ and J are required for open-water efficiency")
    return j * thrust_coefficient / (2.0 * pi * torque_coefficient)
