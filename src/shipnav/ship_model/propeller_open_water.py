"""Data-driven propeller open-water and MMG thrust/torque calculations.

The open-water curve is supplied by the user as a polynomial or tabulated
coefficient set. This module does not guess a propeller series or its geometry.
Body-axis force aggregation uses the project convention x-forward/y-port/
positive-port-yaw.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite, pi

from shipnav.ship_model.propulsion_layout import (
    BodyForceComponent,
    BodyWrench,
    PropellerStation,
    aggregate_body_forces,
)


@dataclass(frozen=True)
class OpenWaterPolynomial:
    """Open-water KT and KQ polynomials in advance ratio J."""

    kt_coefficients: tuple[float, ...]
    kq_coefficients: tuple[float, ...]
    j_min: float
    j_max: float
    curve_id: str

    def validate(self) -> None:
        if not self.curve_id.strip():
            raise ValueError("curve_id must be non-empty")
        if not self.kt_coefficients or not self.kq_coefficients:
            raise ValueError("KT and KQ coefficient arrays must be non-empty")
        if not isfinite(self.j_min) or not isfinite(self.j_max) or self.j_min >= self.j_max:
            raise ValueError("open-water J domain must be finite and increasing")
        for name, values in (
            ("KT", self.kt_coefficients),
            ("KQ", self.kq_coefficients),
        ):
            if any(not isfinite(value) for value in values):
                raise ValueError(f"{name} coefficients must be finite")

    @staticmethod
    def _evaluate(coefficients: tuple[float, ...], advance_ratio: float) -> float:
        value = 0.0
        for coefficient in reversed(coefficients):
            value = value * advance_ratio + coefficient
        return value

    def evaluate(self, advance_ratio: float) -> tuple[float, float]:
        self.validate()
        j = _finite(advance_ratio, "advance_ratio")
        if not self.j_min <= j <= self.j_max:
            raise ValueError(
                f"advance ratio {j:.6g} is outside curve domain "
                f"[{self.j_min:.6g}, {self.j_max:.6g}]"
            )
        return (
            self._evaluate(self.kt_coefficients, j),
            self._evaluate(self.kq_coefficients, j),
        )


@dataclass(frozen=True)
class PropellerOperatingPoint:
    """One propeller's shaft speed and local inflow state."""

    station: PropellerStation
    shaft_rps: float
    ship_surge_mps: float
    wake_fraction: float
    thrust_deduction: float


@dataclass(frozen=True)
class PropellerLoad:
    """Dimensional load and nondimensional operating point for one propeller."""

    station_id: str
    advance_ratio: float
    thrust_coefficient: float
    torque_coefficient: float
    thrust_n: float
    effective_thrust_n: float
    torque_nm: float
    shaft_power_w: float
    body_force: BodyForceComponent


@dataclass(frozen=True)
class PropulsionLoadResult:
    """Combined loads for one or more propellers."""

    loads: tuple[PropellerLoad, ...]
    body_wrench: BodyWrench


def _finite(value: float, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _positive(value: float, name: str) -> float:
    result = _finite(value, name)
    if result <= 0.0:
        raise ValueError(f"{name} must be positive")
    return result


def evaluate_propeller_load(
    operating_point: PropellerOperatingPoint,
    curve: OpenWaterPolynomial,
    water_density_kg_m3: float,
    lpp_m: float,
) -> PropellerLoad:
    """Evaluate one propeller and return its effective body-axis thrust wrench."""
    station = operating_point.station
    diameter = _positive(station.diameter_m, "propeller diameter")
    shaft_rate = _positive(operating_point.shaft_rps, "shaft_rps")
    density = _positive(water_density_kg_m3, "water_density_kg_m3")
    length = _positive(lpp_m, "lpp_m")
    surge = _finite(operating_point.ship_surge_mps, "ship_surge_mps")
    wake = _finite(operating_point.wake_fraction, "wake_fraction")
    deduction = _finite(operating_point.thrust_deduction, "thrust_deduction")
    if not 0.0 <= wake < 1.0:
        raise ValueError("wake_fraction must be in [0, 1)")
    if not 0.0 <= deduction < 1.0:
        raise ValueError("thrust_deduction must be in [0, 1)")

    advance_speed = surge * (1.0 - wake)
    advance_ratio = advance_speed / (shaft_rate * diameter)
    kt, kq = curve.evaluate(advance_ratio)
    thrust = density * shaft_rate**2 * diameter**4 * kt
    torque = density * shaft_rate**2 * diameter**5 * kq
    effective_thrust = (1.0 - deduction) * thrust
    shaft_power = 2.0 * pi * shaft_rate * torque

    component = BodyForceComponent(
        component_id=station.station_id,
        x_over_lpp=station.x_over_lpp,
        y_over_lpp=station.y_over_lpp,
        force_x_n=effective_thrust,
        force_y_n=0.0,
    )
    return PropellerLoad(
        station_id=station.station_id,
        advance_ratio=advance_ratio,
        thrust_coefficient=kt,
        torque_coefficient=kq,
        thrust_n=thrust,
        effective_thrust_n=effective_thrust,
        torque_nm=torque,
        shaft_power_w=shaft_power,
        body_force=component,
    )


def evaluate_propulsion_loads(
    operating_points: tuple[PropellerOperatingPoint, ...]
    | list[PropellerOperatingPoint],
    curves: dict[str, OpenWaterPolynomial],
    water_density_kg_m3: float,
    lpp_m: float,
) -> PropulsionLoadResult:
    """Sum independent propeller loads, including differential-thrust yaw."""
    if not operating_points:
        raise ValueError("at least one propeller operating point is required")
    station_ids = [item.station.station_id for item in operating_points]
    if len(set(station_ids)) != len(station_ids):
        raise ValueError("propeller station ids must be unique")
    loads = []
    for operating_point in operating_points:
        station_id = operating_point.station.station_id
        if station_id not in curves:
            raise ValueError(f"missing open-water curve for {station_id}")
        loads.append(
            evaluate_propeller_load(
                operating_point,
                curves[station_id],
                water_density_kg_m3,
                lpp_m,
            )
        )
    wrench = aggregate_body_forces(
        [item.body_force for item in loads],
        lpp_m=lpp_m,
    )
    return PropulsionLoadResult(loads=tuple(loads), body_wrench=wrench)
