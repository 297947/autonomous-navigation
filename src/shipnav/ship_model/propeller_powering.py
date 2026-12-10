"""Solve the single-screw propeller operating point from resistance and B-series KT/KQ."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite, pi
from collections.abc import Callable
from typing import Any

from shipnav.ship_model.propeller_open_water import OpenWaterPolynomial


@dataclass(frozen=True)
class SingleScrewPoweringResult:
    """One propeller operating point satisfying the required effective thrust."""

    status: str
    reason: str | None
    ship_speed_mps: float
    advance_speed_mps: float
    resistance_total_n: float
    required_propeller_thrust_n: float
    propeller_diameter_m: float
    wake_fraction: float
    thrust_deduction: float
    advance_ratio: float | None
    shaft_rate_rps: float | None
    shaft_rate_rpm: float | None
    thrust_coefficient: float | None
    torque_coefficient: float | None
    gross_propeller_thrust_n: float | None
    effective_hull_thrust_n: float | None
    propeller_torque_nm: float | None
    open_water_power_w: float | None
    delivered_power_w: float | None
    shaft_power_w: float | None
    open_water_efficiency: float | None
    hull_efficiency: float
    relative_rotative_efficiency: float
    shaft_efficiency: float
    effective_power_w: float
    power_balance_relative_error: float | None
    curve_id: str


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _positive(value: Any, name: str) -> float:
    result = _finite(value, name)
    if result <= 0.0:
        raise ValueError(f"{name} must be finite and positive")
    return result


def _bisect_root(function, left: float, right: float, tolerance: float) -> float:
    f_left = function(left)
    f_right = function(right)
    if f_left == 0.0:
        return left
    if f_right == 0.0:
        return right
    if f_left * f_right > 0.0:
        raise ValueError("bisection interval does not bracket a root")
    for _ in range(100):
        midpoint = 0.5 * (left + right)
        f_mid = function(midpoint)
        if abs(f_mid) <= tolerance or right - left <= tolerance:
            return midpoint
        if f_left * f_mid > 0.0:
            left = midpoint
            f_left = f_mid
        else:
            right = midpoint
            f_right = f_mid
    return 0.5 * (left + right)


def solve_single_screw_propeller_operating_point(
    ship_speed_mps: float,
    resistance_total_n: float,
    propeller_diameter_m: float,
    water_density_kg_m3: float,
    wake_fraction: float,
    thrust_deduction: float,
    open_water_curve: OpenWaterPolynomial,
    relative_rotative_efficiency: float = 0.99,
    shaft_efficiency: float = 0.99,
    j_min: float = 0.02,
    grid_points: int = 300,
    root_tolerance: float = 1.0e-10,
) -> SingleScrewPoweringResult:
    """Solve J, shaft RPM and power from the resistance/thrust balance.

    The balance is:
      T_required = R_T / (1 - t)
      T_propeller = rho * n^2 * D^4 * K_T(J)
      J = V * (1 - w) / (n * D)

    No engine/gearbox map or CPP pitch schedule is inferred. The returned
    shaft power is the ideal steady-state requirement for the supplied curve
    and propulsion factors.
    """
    speed = _positive(ship_speed_mps, "ship_speed_mps")
    resistance = _positive(resistance_total_n, "resistance_total_n")
    diameter = _positive(propeller_diameter_m, "propeller_diameter_m")
    density = _positive(water_density_kg_m3, "water_density_kg_m3")
    wake = _finite(wake_fraction, "wake_fraction")
    deduction = _finite(thrust_deduction, "thrust_deduction")
    eta_r = _positive(
        relative_rotative_efficiency,
        "relative_rotative_efficiency",
    )
    eta_s = _positive(shaft_efficiency, "shaft_efficiency")
    lower_requested = _positive(j_min, "j_min")
    tolerance = _positive(root_tolerance, "root_tolerance")
    if not 0.0 <= wake < 1.0:
        raise ValueError("wake_fraction must be in [0, 1)")
    if not 0.0 <= deduction < 1.0:
        raise ValueError("thrust_deduction must be in [0, 1)")
    if eta_r > 1.2:
        raise ValueError("relative_rotative_efficiency must not exceed 1.2")
    if eta_s > 1.0:
        raise ValueError("shaft_efficiency must not exceed 1.0")
    if isinstance(grid_points, bool) or not isinstance(grid_points, int) or grid_points < 20:
        raise ValueError("grid_points must be an integer of at least 20")

    open_water_curve.validate()
    lower = max(lower_requested, open_water_curve.j_min)
    upper = open_water_curve.j_max
    if lower >= upper:
        raise ValueError("no positive J interval remains inside the open-water curve")

    advance_speed = speed * (1.0 - wake)
    required_thrust = resistance / (1.0 - deduction)
    required_dimensionless = required_thrust / (
        density * advance_speed**2 * diameter**2
    )

    def thrust_ratio_residual(j_value: float) -> float:
        kt, _ = open_water_curve.evaluate(j_value)
        return kt / j_value**2 - required_dimensionless

    samples = [
        lower + (upper - lower) * index / (grid_points - 1)
        for index in range(grid_points)
    ]
    valid_samples = []
    for j_value in samples:
        kt, kq = open_water_curve.evaluate(j_value)
        if kt > 0.0 and kq > 0.0:
            valid_samples.append((j_value, thrust_ratio_residual(j_value)))

    bracket = None
    for left, right in zip(valid_samples, valid_samples[1:]):
        if left[1] == 0.0:
            bracket = (left[0], left[0])
            break
        if left[1] * right[1] <= 0.0:
            bracket = (left[0], right[0])
            break

    if bracket is None:
        return SingleScrewPoweringResult(
            status="no_open_water_solution",
            reason=(
                "required thrust does not intersect the positive-thrust, "
                "positive-torque part of the supplied open-water curve"
            ),
            ship_speed_mps=speed,
            advance_speed_mps=advance_speed,
            resistance_total_n=resistance,
            required_propeller_thrust_n=required_thrust,
            propeller_diameter_m=diameter,
            wake_fraction=wake,
            thrust_deduction=deduction,
            advance_ratio=None,
            shaft_rate_rps=None,
            shaft_rate_rpm=None,
            thrust_coefficient=None,
            torque_coefficient=None,
            gross_propeller_thrust_n=None,
            effective_hull_thrust_n=None,
            propeller_torque_nm=None,
            open_water_power_w=None,
            delivered_power_w=None,
            shaft_power_w=None,
            open_water_efficiency=None,
            hull_efficiency=(1.0 - deduction) / (1.0 - wake),
            relative_rotative_efficiency=eta_r,
            shaft_efficiency=eta_s,
            effective_power_w=resistance * speed,
            power_balance_relative_error=None,
            curve_id=open_water_curve.curve_id,
        )

    if bracket[0] == bracket[1]:
        advance_ratio = bracket[0]
    else:
        advance_ratio = _bisect_root(
            thrust_ratio_residual,
            bracket[0],
            bracket[1],
            tolerance,
        )

    kt, kq = open_water_curve.evaluate(advance_ratio)
    if kt <= 0.0 or kq <= 0.0:
        raise ArithmeticError("root lies outside the positive KT/KQ operating region")

    shaft_rate = advance_speed / (advance_ratio * diameter)
    gross_thrust = density * shaft_rate**2 * diameter**4 * kt
    effective_thrust = (1.0 - deduction) * gross_thrust
    torque = density * shaft_rate**2 * diameter**5 * kq
    open_water_power = 2.0 * pi * shaft_rate * torque
    delivered_power = open_water_power / eta_r
    shaft_power = delivered_power / eta_s
    eta_o = advance_ratio * kt / (2.0 * pi * kq)
    eta_h = (1.0 - deduction) / (1.0 - wake)
    effective_power = resistance * speed
    delivered_power_from_efficiencies = effective_power / (eta_h * eta_r * eta_o)
    power_error = (
        delivered_power - delivered_power_from_efficiencies
    ) / delivered_power_from_efficiencies

    return SingleScrewPoweringResult(
        status="solved",
        reason=None,
        ship_speed_mps=speed,
        advance_speed_mps=advance_speed,
        resistance_total_n=resistance,
        required_propeller_thrust_n=required_thrust,
        propeller_diameter_m=diameter,
        wake_fraction=wake,
        thrust_deduction=deduction,
        advance_ratio=advance_ratio,
        shaft_rate_rps=shaft_rate,
        shaft_rate_rpm=60.0 * shaft_rate,
        thrust_coefficient=kt,
        torque_coefficient=kq,
        gross_propeller_thrust_n=gross_thrust,
        effective_hull_thrust_n=effective_thrust,
        propeller_torque_nm=torque,
        open_water_power_w=open_water_power,
        delivered_power_w=delivered_power,
        shaft_power_w=shaft_power,
        open_water_efficiency=eta_o,
        hull_efficiency=eta_h,
        relative_rotative_efficiency=eta_r,
        shaft_efficiency=eta_s,
        effective_power_w=effective_power,
        power_balance_relative_error=power_error,
        curve_id=open_water_curve.curve_id,
    )


def solve_single_screw_speed_at_fixed_shaft_rate(
    shaft_rate_rps: float,
    resistance_function: Callable[[float], float],
    propeller_diameter_m: float,
    water_density_kg_m3: float,
    wake_fraction: float,
    thrust_deduction: float,
    open_water_curve: OpenWaterPolynomial,
    speed_min_mps: float,
    speed_max_mps: float,
    relative_rotative_efficiency: float = 0.99,
    shaft_efficiency: float = 0.99,
    grid_points: int = 300,
    root_tolerance: float = 1.0e-9,
) -> SingleScrewPoweringResult:
    """Solve steady ship speed for a fixed shaft rate and resistance curve.

    This is the inverse of the usual powering calculation: shaft RPM is held
    fixed, and the equilibrium speed is found from
        (1 - t) * rho * n^2 * D^4 * KT(J) = R_T(U),
        J = U * (1 - w) / (n * D).
    It is useful for estimating speed loss when the shaft rate cannot be raised
    to compensate for a shallow-water resistance increment. It does not model an
    engine governor, torque limit or transient propeller/engine dynamics.
    """
    shaft_rate = _positive(shaft_rate_rps, "shaft_rate_rps")
    diameter = _positive(propeller_diameter_m, "propeller_diameter_m")
    density = _positive(water_density_kg_m3, "water_density_kg_m3")
    wake = _finite(wake_fraction, "wake_fraction")
    deduction = _finite(thrust_deduction, "thrust_deduction")
    lower_speed = _positive(speed_min_mps, "speed_min_mps")
    upper_speed = _positive(speed_max_mps, "speed_max_mps")
    eta_r = _positive(
        relative_rotative_efficiency,
        "relative_rotative_efficiency",
    )
    eta_s = _positive(shaft_efficiency, "shaft_efficiency")
    tolerance = _positive(root_tolerance, "root_tolerance")
    if lower_speed >= upper_speed:
        raise ValueError("speed_min_mps must be less than speed_max_mps")
    if not 0.0 <= wake < 1.0:
        raise ValueError("wake_fraction must be in [0, 1)")
    if not 0.0 <= deduction < 1.0:
        raise ValueError("thrust_deduction must be in [0, 1)")
    if eta_r > 1.2:
        raise ValueError("relative_rotative_efficiency must not exceed 1.2")
    if eta_s > 1.0:
        raise ValueError("shaft_efficiency must not exceed 1.0")
    if (
        isinstance(grid_points, bool)
        or not isinstance(grid_points, int)
        or grid_points < 20
    ):
        raise ValueError("grid_points must be an integer of at least 20")

    open_water_curve.validate()

    def operating_terms(speed: float):
        resistance = _positive(resistance_function(speed), "resistance_total_n")
        advance_speed = speed * (1.0 - wake)
        advance_ratio = advance_speed / (shaft_rate * diameter)
        if not open_water_curve.j_min <= advance_ratio <= open_water_curve.j_max:
            return None
        kt, kq = open_water_curve.evaluate(advance_ratio)
        if kt <= 0.0 or kq <= 0.0:
            return None
        gross_thrust = density * shaft_rate**2 * diameter**4 * kt
        effective_thrust = (1.0 - deduction) * gross_thrust
        return {
            "speed": speed,
            "resistance": resistance,
            "advance_speed": advance_speed,
            "advance_ratio": advance_ratio,
            "kt": kt,
            "kq": kq,
            "gross_thrust": gross_thrust,
            "effective_thrust": effective_thrust,
            "residual": effective_thrust - resistance,
        }

    samples = [
        lower_speed + (upper_speed - lower_speed) * index / (grid_points - 1)
        for index in range(grid_points)
    ]
    valid = []
    for speed in samples:
        terms = operating_terms(speed)
        if terms is not None:
            valid.append(terms)

    bracket = None
    for left, right in zip(valid, valid[1:]):
        if left["residual"] == 0.0:
            bracket = (left["speed"], left["speed"])
            break
        if left["residual"] * right["residual"] <= 0.0:
            bracket = (left["speed"], right["speed"])
            break

    if bracket is None:
        return SingleScrewPoweringResult(
            status="no_fixed_rpm_equilibrium",
            reason=(
                "fixed shaft rate does not intersect the positive-thrust, "
                "positive-torque resistance balance within the requested speed range"
            ),
            ship_speed_mps=float("nan"),
            advance_speed_mps=float("nan"),
            resistance_total_n=float("nan"),
            required_propeller_thrust_n=float("nan"),
            propeller_diameter_m=diameter,
            wake_fraction=wake,
            thrust_deduction=deduction,
            advance_ratio=None,
            shaft_rate_rps=shaft_rate,
            shaft_rate_rpm=60.0 * shaft_rate,
            thrust_coefficient=None,
            torque_coefficient=None,
            gross_propeller_thrust_n=None,
            effective_hull_thrust_n=None,
            propeller_torque_nm=None,
            open_water_power_w=None,
            delivered_power_w=None,
            shaft_power_w=None,
            open_water_efficiency=None,
            hull_efficiency=(1.0 - deduction) / (1.0 - wake),
            relative_rotative_efficiency=eta_r,
            shaft_efficiency=eta_s,
            effective_power_w=float("nan"),
            power_balance_relative_error=None,
            curve_id=open_water_curve.curve_id,
        )

    if bracket[0] == bracket[1]:
        equilibrium_speed = bracket[0]
    else:
        def residual(speed: float) -> float:
            terms = operating_terms(speed)
            if terms is None:
                raise ValueError("fixed-RPM root left the valid open-water domain")
            return float(terms["residual"])

        equilibrium_speed = _bisect_root(
            residual,
            bracket[0],
            bracket[1],
            tolerance,
        )

    terms = operating_terms(equilibrium_speed)
    if terms is None:
        raise ArithmeticError("fixed-RPM equilibrium lies outside the open-water domain")
    kt = float(terms["kt"])
    kq = float(terms["kq"])
    torque = density * shaft_rate**2 * diameter**5 * kq
    open_water_power = 2.0 * pi * shaft_rate * torque
    delivered_power = open_water_power / eta_r
    shaft_power = delivered_power / eta_s
    eta_o = float(terms["advance_ratio"]) * kt / (2.0 * pi * kq)
    resistance = float(terms["resistance"])
    effective_power = resistance * equilibrium_speed
    eta_h = (1.0 - deduction) / (1.0 - wake)
    delivered_from_efficiencies = effective_power / (eta_h * eta_r * eta_o)
    power_error = (
        delivered_power - delivered_from_efficiencies
    ) / delivered_from_efficiencies

    return SingleScrewPoweringResult(
        status="solved",
        reason=None,
        ship_speed_mps=equilibrium_speed,
        advance_speed_mps=float(terms["advance_speed"]),
        resistance_total_n=resistance,
        required_propeller_thrust_n=resistance / (1.0 - deduction),
        propeller_diameter_m=diameter,
        wake_fraction=wake,
        thrust_deduction=deduction,
        advance_ratio=float(terms["advance_ratio"]),
        shaft_rate_rps=shaft_rate,
        shaft_rate_rpm=60.0 * shaft_rate,
        thrust_coefficient=kt,
        torque_coefficient=kq,
        gross_propeller_thrust_n=float(terms["gross_thrust"]),
        effective_hull_thrust_n=float(terms["effective_thrust"]),
        propeller_torque_nm=torque,
        open_water_power_w=open_water_power,
        delivered_power_w=delivered_power,
        shaft_power_w=shaft_power,
        open_water_efficiency=eta_o,
        hull_efficiency=eta_h,
        relative_rotative_efficiency=eta_r,
        shaft_efficiency=eta_s,
        effective_power_w=effective_power,
        power_balance_relative_error=power_error,
        curve_id=open_water_curve.curve_id,
    )
