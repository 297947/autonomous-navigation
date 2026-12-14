"""Single-rudder MMG inflow and normal-force model in project ENU axes.

The hydrodynamic equations are evaluated in the Yasukawa-Yoshimura native
starboard-positive/clockwise convention, then force and moment signs are
transformed together to project x-forward/y-port/positive-port-yaw axes.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import asin, atan2, cos, hypot, isfinite, pi, sin, sqrt

from shipnav.ship_model.propulsion_layout import BodyWrench


@dataclass(frozen=True)
class RudderGeometry:
    """Geometric properties of one rudder."""

    rudder_id: str
    area_m2: float
    height_m: float
    x_r_over_lpp: float


@dataclass(frozen=True)
class RudderInteractionParameters:
    """MMG hull-propeller-rudder interaction parameters for one rudder."""

    one_minus_t_r: float
    a_h: float
    x_h_over_lpp: float
    epsilon: float
    kappa: float
    gamma_r_plus: float
    gamma_r_minus: float
    l_r_over_lpp: float
    eta: float = 1.0


@dataclass(frozen=True)
class RudderOperatingPoint:
    """Ship motion, rudder command and local propeller operating data."""

    surge_mps: float
    sway_port_midship_mps: float
    yaw_rate_ccw_radps: float
    rudder_port_rad: float
    propeller_kt: float
    propeller_advance_ratio: float
    propeller_wake_fraction: float


@dataclass(frozen=True)
class RudderLoad:
    """Rudder normal force and resultant body wrench in project ENU axes."""

    rudder_id: str
    beta_rad: float
    beta_r_rad: float
    rudder_inflow_angle_rad: float
    rudder_inflow_speed_mps: float
    rudder_normal_force_native_n: float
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


def _validate_parameters(
    geometry: RudderGeometry,
    interaction: RudderInteractionParameters,
) -> None:
    if not geometry.rudder_id.strip():
        raise ValueError("rudder_id must be non-empty")
    _positive(geometry.area_m2, "rudder area")
    _positive(geometry.height_m, "rudder height")
    _finite(geometry.x_r_over_lpp, "x_r_over_lpp")
    for name, value in (
        ("one_minus_t_r", interaction.one_minus_t_r),
        ("a_h", interaction.a_h),
        ("epsilon", interaction.epsilon),
        ("kappa", interaction.kappa),
        ("gamma_r_plus", interaction.gamma_r_plus),
        ("gamma_r_minus", interaction.gamma_r_minus),
        ("eta", interaction.eta),
    ):
        _finite(value, name)
    if not 0.0 <= interaction.one_minus_t_r <= 1.0:
        raise ValueError("one_minus_t_r must be in [0, 1]")
    if interaction.epsilon <= 0.0:
        raise ValueError("epsilon must be positive")
    if interaction.kappa < 0.0:
        raise ValueError("kappa must be non-negative")
    if interaction.gamma_r_plus <= 0.0 or interaction.gamma_r_minus <= 0.0:
        raise ValueError("gamma_R branches must be positive")
    if not 0.0 <= interaction.eta <= 1.0:
        raise ValueError("eta must be in [0, 1]")
    _finite(interaction.x_h_over_lpp, "x_h_over_lpp")
    _finite(interaction.l_r_over_lpp, "l_r_over_lpp")


def evaluate_mmg_rudder_load(
    geometry: RudderGeometry,
    interaction: RudderInteractionParameters,
    operating_point: RudderOperatingPoint,
    water_density_kg_m3: float,
    lpp_m: float,
) -> RudderLoad:
    """Evaluate MMG rudder forces using the target's project ENU state.

    The MMG inflow equations are evaluated in the source standard convention:
    y-starboard-positive, positive clockwise yaw and beta positive for port drift.
    Project ENU sway/yaw/rudder signs are converted to that basis first.
    """
    _validate_parameters(geometry, interaction)
    density = _positive(water_density_kg_m3, "water_density_kg_m3")
    length = _positive(lpp_m, "lpp_m")
    surge = _finite(operating_point.surge_mps, "surge_mps")
    sway_port = _finite(
        operating_point.sway_port_midship_mps,
        "sway_port_midship_mps",
    )
    yaw_ccw = _finite(
        operating_point.yaw_rate_ccw_radps,
        "yaw_rate_ccw_radps",
    )
    rudder_port = _finite(operating_point.rudder_port_rad, "rudder_port_rad")
    kt = _finite(operating_point.propeller_kt, "propeller_kt")
    advance = _finite(
        operating_point.propeller_advance_ratio,
        "propeller_advance_ratio",
    )
    wake = _finite(
        operating_point.propeller_wake_fraction,
        "propeller_wake_fraction",
    )
    if not 0.0 <= wake < 1.0:
        raise ValueError("propeller_wake_fraction must be in [0, 1)")

    speed = hypot(surge, sway_port)
    if speed <= 1.0e-8:
        raise ValueError("ship speed must be non-zero")
    if surge <= 0.0:
        raise ValueError("surge speed must be positive for this ahead-operation model")

    # Convert project ENU to standard MMG native axes.
    sway_starboard = -sway_port
    yaw_clockwise = -yaw_ccw
    rudder_starboard = -rudder_port
    beta = asin(max(-1.0, min(1.0, -sway_starboard / speed)))
    r_prime = yaw_clockwise * length / speed

    beta_r = beta - interaction.l_r_over_lpp * r_prime
    gamma_r = (
        interaction.gamma_r_plus
        if beta_r >= 0.0
        else interaction.gamma_r_minus
    )
    v_r = speed * gamma_r * beta_r

    if abs(advance) > 1.0e-8:
        induced_argument = 1.0 + 8.0 * kt / (pi * advance**2)
        induced_root = sqrt(max(0.0, induced_argument))
        slipstream_factor = (
            1.0
            + interaction.kappa * (induced_root - 1.0)
        )
        u_r = (
            interaction.epsilon
            * (1.0 - wake)
            * surge
            * sqrt(
                interaction.eta * slipstream_factor**2
                + (1.0 - interaction.eta)
            )
        )
    else:
        u_r = interaction.epsilon * (1.0 - wake) * surge

    rudder_speed = hypot(u_r, v_r)
    alpha_r = rudder_starboard - atan2(v_r, u_r)
    aspect_ratio = geometry.height_m**2 / geometry.area_m2
    lift_slope = 6.13 * aspect_ratio / (aspect_ratio + 2.25)
    normal_force = (
        0.5
        * density
        * geometry.area_m2
        * rudder_speed**2
        * lift_slope
        * sin(alpha_r)
    )

    x_r = geometry.x_r_over_lpp * length
    x_h = interaction.x_h_over_lpp * length
    x_r_native = (
        -interaction.one_minus_t_r
        * normal_force
        * sin(rudder_starboard)
    )
    y_r_native = (
        -(1.0 + interaction.a_h)
        * normal_force
        * cos(rudder_starboard)
    )
    n_r_native = (
        -(x_r + interaction.a_h * x_h)
        * normal_force
        * cos(rudder_starboard)
    )

    # Convert force and yaw-moment signs back to project ENU.
    return RudderLoad(
        rudder_id=geometry.rudder_id,
        beta_rad=beta,
        beta_r_rad=beta_r,
        rudder_inflow_angle_rad=alpha_r,
        rudder_inflow_speed_mps=rudder_speed,
        rudder_normal_force_native_n=normal_force,
        body_wrench=BodyWrench(
            force_x_n=x_r_native,
            force_y_n=-y_r_native,
            yaw_moment_nm=-n_r_native,
        ),
    )


def sum_rudder_wrenches(loads: tuple[RudderLoad, ...] | list[RudderLoad]) -> BodyWrench:
    """Sum independent rudder wrenches; interaction coupling must be modelled upstream."""
    if not loads:
        raise ValueError("at least one rudder load is required")
    ids = [item.rudder_id for item in loads]
    if len(set(ids)) != len(ids):
        raise ValueError("rudder ids must be unique")
    return BodyWrench(
        force_x_n=sum(item.body_wrench.force_x_n for item in loads),
        force_y_n=sum(item.body_wrench.force_y_n for item in loads),
        yaw_moment_nm=sum(item.body_wrench.yaw_moment_nm for item in loads),
    )
