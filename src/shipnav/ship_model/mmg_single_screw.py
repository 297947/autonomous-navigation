"""Generic single-screw/single-rudder 3-DOF MMG backend in project ENU axes.

Hull derivatives may be supplied in beta or sin(beta) basis. Propeller open-water
curves, resistance coefficients, wake law and rudder geometry are explicit inputs;
this backend never invents target-specific appendage data.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import asin, cos, exp, hypot, isfinite, pi, sin
from typing import Any, Literal

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.mmg_inverse_dynamics import MMGMassProperties
from shipnav.ship_model.mmg_rudder import (
    RudderGeometry,
    RudderInteractionParameters,
    RudderLoad,
    RudderOperatingPoint,
    evaluate_mmg_rudder_load,
)
from shipnav.ship_model.propeller_open_water import (
    OpenWaterPolynomial,
    PropellerLoad,
    PropellerOperatingPoint,
    evaluate_propeller_load,
)
from shipnav.ship_model.propulsion_layout import (
    BodyWrench,
    PropellerStation,
    aggregate_body_forces,
)

LateralBasis = Literal["beta", "sin_beta"]
WakeLawKind = Literal["constant", "gaussian", "mmg_c1c2"]


@dataclass(frozen=True)
class MMGBetaHullDerivatives:
    """Raw nondimensional hull derivatives in project ENU beta basis."""

    x_beta_beta: float
    x_beta_r: float
    x_rr: float
    x_beta4: float
    y_beta: float
    y_r: float
    y_beta3: float
    y_beta2_r: float
    y_beta_r2: float
    y_r3: float
    n_beta: float
    n_r: float
    n_beta3: float
    n_beta2_r: float
    n_beta_r2: float
    n_r3: float

    def validate(self) -> None:
        for name, value in self.__dict__.items():
            _finite(value, f"hull_derivatives.{name}")


@dataclass(frozen=True)
class ResistanceCoefficientCurve:
    """Positive resistance magnitude R0' tabulated against resultant speed."""

    speed_mps: tuple[float, ...]
    r0_prime: tuple[float, ...]

    def validate(self) -> None:
        if len(self.speed_mps) < 2 or len(self.speed_mps) != len(self.r0_prime):
            raise ValueError(
                "resistance curve needs matching speed and R0 arrays of length >= 2"
            )
        speeds = tuple(_positive(value, "resistance speed") for value in self.speed_mps)
        values = tuple(_positive(value, "R0_prime") for value in self.r0_prime)
        if any(right <= left for left, right in zip(speeds, speeds[1:])):
            raise ValueError("resistance curve speeds must be strictly increasing")
        if any(not isfinite(value) for value in values):
            raise ValueError("resistance curve values must be finite")

    def evaluate(self, speed_mps: float) -> float:
        self.validate()
        speed = _finite(speed_mps, "speed_mps")
        if speed < self.speed_mps[0] or speed > self.speed_mps[-1]:
            raise ValueError(
                f"speed {speed:.6g} m/s is outside resistance curve domain "
                f"[{self.speed_mps[0]:.6g}, {self.speed_mps[-1]:.6g}]"
            )
        for index in range(len(self.speed_mps) - 1):
            left_speed = self.speed_mps[index]
            right_speed = self.speed_mps[index + 1]
            if left_speed <= speed <= right_speed:
                fraction = (speed - left_speed) / (right_speed - left_speed)
                return (
                    self.r0_prime[index]
                    + fraction * (self.r0_prime[index + 1] - self.r0_prime[index])
                )
        return self.r0_prime[-1]


@dataclass(frozen=True)
class PropellerWakeLaw:
    """Wake-fraction model evaluated in the source MMG native yaw convention."""

    kind: WakeLawKind
    w_p0: float
    gaussian_coefficient: float = 4.0
    c1_positive: float = 0.0
    c2_positive: float = 1.0
    c1_negative: float = 0.0
    c2_negative: float = 1.0

    def validate(self) -> None:
        if self.kind not in ("constant", "gaussian", "mmg_c1c2"):
            raise ValueError(
                "wake-law kind must be 'constant', 'gaussian' or 'mmg_c1c2'"
            )
        wake = _finite(self.w_p0, "w_p0")
        if not 0.0 <= wake < 1.0:
            raise ValueError("w_p0 must be in [0, 1)")
        if self.kind == "constant":
            return
        if self.kind == "gaussian":
            _positive(self.gaussian_coefficient, "gaussian_coefficient")
        else:
            for name, value in (
                ("c1_positive", self.c1_positive),
                ("c1_negative", self.c1_negative),
                ("c2_positive", self.c2_positive),
                ("c2_negative", self.c2_negative),
            ):
                _positive(value, name)

    @classmethod
    def from_prior_sample(cls, sample: dict[str, Any]) -> "PropellerWakeLaw":
        """Build a constant-wake law from the Yoshimura-derived prior sample.

        The published Yoshimura method treats propeller effective wake as
        approximately constant during manoeuvring. This uses the sample's
        implied w_P0 only; it does not invent beta-dependent C1/C2 coefficients.
        """
        wake_prior = sample.get("propeller_wake_prior", {})
        if not isinstance(wake_prior, dict) or "w_P0" not in wake_prior:
            raise ValueError("prior sample is missing propeller_wake_prior.w_P0")
        return cls(
            kind="constant",
            w_p0=_finite(wake_prior["w_P0"], "propeller_wake_prior.w_P0"),
        )

    def evaluate(self, beta_p_native_rad: float) -> float:
        self.validate()
        beta_p = _finite(beta_p_native_rad, "beta_p_native_rad")
        if self.kind == "constant":
            wake = self.w_p0
        elif self.kind == "gaussian":
            wake = self.w_p0 * exp(
                -self.gaussian_coefficient * beta_p**2
            )
        else:
            if beta_p >= 0.0:
                c1, c2 = self.c1_positive, self.c2_positive
            else:
                c1, c2 = self.c1_negative, self.c2_negative
            ratio = 1.0 + (1.0 - exp(-c1 * abs(beta_p))) * (c2 - 1.0)
            wake = 1.0 - (1.0 - self.w_p0) * ratio
        if not 0.0 <= wake < 1.0:
            raise ValueError(
                f"wake law returned {wake:.6g}, outside the physical interval [0, 1)"
            )
        return wake


@dataclass(frozen=True)
class SingleScrewPropellerConfiguration:
    station: PropellerStation
    open_water_curve: OpenWaterPolynomial
    wake_law: PropellerWakeLaw
    thrust_deduction: float


@dataclass(frozen=True)
class SingleRudderConfiguration:
    geometry: RudderGeometry
    interaction: RudderInteractionParameters


@dataclass(frozen=True)
class MMGForceBreakdown:
    """Dimensional force breakdown in project ENU body axes."""

    beta_rad: float
    lateral_basis_value: float
    yaw_rate_prime: float
    resistance_coefficient: float
    wake_fraction: float
    hull_wrench: BodyWrench
    propeller_load: PropellerLoad
    propeller_wrench: BodyWrench
    rudder_load: RudderLoad
    total_wrench: BodyWrench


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


class MMGSingleScrewSingleRudderModel:
    """Three-DOF MMG model with explicit target-vessel physical inputs.

    ShipState sway is the lateral velocity at the centre of gravity, port-positive.
    Hull beta is calculated at midship using beta=asin(v_m_port/U). Propeller wake
    and rudder inflow use the native MMG convention internally; all returned
    forces and moments use project ENU x-forward/y-port/yaw-port-positive axes.

    The model is conditional on a single-screw/single-rudder architecture. It
    accepts actual rudder angle (rate/angle actuator limits are a separate layer).
    """

    def __init__(
        self,
        lpp_m: float,
        draft_m: float,
        water_density_kg_m3: float,
        mass_properties: MMGMassProperties,
        hull_derivatives: MMGBetaHullDerivatives,
        resistance_curve: ResistanceCoefficientCurve,
        propeller: SingleScrewPropellerConfiguration,
        rudder: SingleRudderConfiguration,
        lateral_basis: LateralBasis = "beta",
    ) -> None:
        self.lpp_m = _positive(lpp_m, "lpp_m")
        self.draft_m = _positive(draft_m, "draft_m")
        self.water_density_kg_m3 = _positive(
            water_density_kg_m3,
            "water_density_kg_m3",
        )
        if lateral_basis not in ("beta", "sin_beta"):
            raise ValueError("lateral_basis must be 'beta' or 'sin_beta'")
        self.lateral_basis = lateral_basis
        self.mass_properties = mass_properties
        self.hull_derivatives = hull_derivatives
        self.resistance_curve = resistance_curve
        self.propeller = propeller
        self.rudder = rudder

        _positive(mass_properties.mass_kg, "mass_kg")
        _finite(mass_properties.added_mass_x_kg, "added_mass_x_kg")
        _finite(mass_properties.added_mass_y_kg, "added_mass_y_kg")
        _positive(mass_properties.inertia_zg_kgm2, "inertia_zg_kgm2")
        _finite(mass_properties.added_inertia_z_kgm2, "added_inertia_z_kgm2")
        _finite(mass_properties.x_g_m, "x_g_m")
        if mass_properties.added_mass_x_kg < 0.0:
            raise ValueError("added_mass_x_kg must be non-negative")
        if mass_properties.added_mass_y_kg < 0.0:
            raise ValueError("added_mass_y_kg must be non-negative")
        if mass_properties.added_inertia_z_kgm2 < 0.0:
            raise ValueError("added_inertia_z_kgm2 must be non-negative")
        self.hull_derivatives.validate()
        self.resistance_curve.validate()
        self.propeller.open_water_curve.validate()
        self.propeller.wake_law.validate()
        _finite(self.propeller.thrust_deduction, "thrust_deduction")
        if not 0.0 <= self.propeller.thrust_deduction < 1.0:
            raise ValueError("thrust_deduction must be in [0, 1)")

    @classmethod
    def from_prior_sample(
        cls,
        sample: dict[str, Any],
        resistance_curve: ResistanceCoefficientCurve,
        propeller: SingleScrewPropellerConfiguration,
        rudder: SingleRudderConfiguration,
        lateral_basis: LateralBasis = "beta",
    ) -> MMGSingleScrewSingleRudderModel:
        """Build a model from one joint prior draw plus explicit missing inputs.

        The prior draw supplies geometry, mass/added-mass properties and raw
        project-ENU beta derivatives. Resistance, propeller curve/wake/shaft
        arrangement and rudder geometry remain explicit caller inputs.
        """
        if sample.get("status") != "prior_scenario_not_target_identification":
            raise ValueError("sample is not a recognized target prior scenario")
        geometry = sample.get("geometry", {})
        mass = sample.get("mass_properties", {})
        hull = sample.get("raw_hull_derivatives_project_enu_beta_basis", {})
        required_hull = (
            "X_beta_beta",
            "X_beta_r",
            "X_rr",
            "X_beta4",
            "Y_beta",
            "Y_r",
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
        missing_hull = [name for name in required_hull if name not in hull]
        if missing_hull:
            raise ValueError(f"prior sample is missing hull derivatives: {missing_hull}")
        required_mass = (
            "m_kg",
            "m_x_kg",
            "m_y_kg",
            "I_zG_kgm2",
            "J_z_kgm2",
            "x_G_m",
        )
        missing_mass = [name for name in required_mass if name not in mass]
        if missing_mass:
            raise ValueError(f"prior sample is missing mass properties: {missing_mass}")

        return cls(
            lpp_m=_positive(geometry.get("Lpp_m"), "geometry.Lpp_m"),
            draft_m=_positive(geometry.get("draft_m"), "geometry.draft_m"),
            water_density_kg_m3=_positive(
                geometry.get("water_density_kg_m3"),
                "geometry.water_density_kg_m3",
            ),
            mass_properties=MMGMassProperties(
                mass_kg=_positive(mass["m_kg"], "mass_properties.m_kg"),
                added_mass_x_kg=_finite(
                    mass["m_x_kg"], "mass_properties.m_x_kg"
                ),
                added_mass_y_kg=_finite(
                    mass["m_y_kg"], "mass_properties.m_y_kg"
                ),
                inertia_zg_kgm2=_positive(
                    mass["I_zG_kgm2"], "mass_properties.I_zG_kgm2"
                ),
                added_inertia_z_kgm2=_finite(
                    mass["J_z_kgm2"], "mass_properties.J_z_kgm2"
                ),
                x_g_m=_finite(mass["x_G_m"], "mass_properties.x_G_m"),
            ),
            hull_derivatives=MMGBetaHullDerivatives(
                x_beta_beta=_finite(hull["X_beta_beta"], "X_beta_beta"),
                x_beta_r=_finite(hull["X_beta_r"], "X_beta_r"),
                x_rr=_finite(hull["X_rr"], "X_rr"),
                x_beta4=_finite(hull["X_beta4"], "X_beta4"),
                y_beta=_finite(hull["Y_beta"], "Y_beta"),
                y_r=_finite(hull["Y_r"], "Y_r"),
                y_beta3=_finite(hull["Y_beta3"], "Y_beta3"),
                y_beta2_r=_finite(hull["Y_beta2_r"], "Y_beta2_r"),
                y_beta_r2=_finite(hull["Y_beta_r2"], "Y_beta_r2"),
                y_r3=_finite(hull["Y_r3"], "Y_r3"),
                n_beta=_finite(hull["N_beta"], "N_beta"),
                n_r=_finite(hull["N_r"], "N_r"),
                n_beta3=_finite(hull["N_beta3"], "N_beta3"),
                n_beta2_r=_finite(hull["N_beta2_r"], "N_beta2_r"),
                n_beta_r2=_finite(hull["N_beta_r2"], "N_beta_r2"),
                n_r3=_finite(hull["N_r3"], "N_r3"),
            ),
            resistance_curve=resistance_curve,
            propeller=propeller,
            rudder=rudder,
            lateral_basis=lateral_basis,
        )

    def force_breakdown(
        self,
        state: ShipState,
        rudder_angle_port_rad: float,
        propeller_rps: float,
    ) -> MMGForceBreakdown:
        """Calculate hull, propeller and rudder forces for one instantaneous state."""
        p = self.mass_properties
        u = _finite(state.surge_mps, "surge_mps")
        sway_cg = _finite(state.sway_mps, "sway_mps")
        yaw = _finite(state.yaw_rate_radps, "yaw_rate_radps")
        rudder_angle = _finite(rudder_angle_port_rad, "rudder_angle_port_rad")
        shaft_rate = _positive(propeller_rps, "propeller_rps")
        if u <= 0.0:
            raise ValueError("surge speed must be positive for ahead-operation model")

        sway_midship = sway_cg - p.x_g_m * yaw
        speed = hypot(u, sway_midship)
        if speed <= 1.0e-8:
            raise ValueError("resultant ship speed must be non-zero")
        beta = asin(max(-1.0, min(1.0, sway_midship / speed)))
        lateral_value = beta if self.lateral_basis == "beta" else sin(beta)
        r_prime_project = yaw * self.lpp_m / speed
        r_prime_native = -r_prime_project

        d = self.hull_derivatives
        x_prime = (
            -self.resistance_curve.evaluate(speed)
            + d.x_beta_beta * lateral_value**2
            + d.x_beta_r * lateral_value * r_prime_project
            + d.x_rr * r_prime_project**2
            + d.x_beta4 * lateral_value**4
        )
        y_prime = (
            d.y_beta * lateral_value
            + d.y_r * r_prime_project
            + d.y_beta3 * lateral_value**3
            + d.y_beta2_r * lateral_value**2 * r_prime_project
            + d.y_beta_r2 * lateral_value * r_prime_project**2
            + d.y_r3 * r_prime_project**3
        )
        n_prime = (
            d.n_beta * lateral_value
            + d.n_r * r_prime_project
            + d.n_beta3 * lateral_value**3
            + d.n_beta2_r * lateral_value**2 * r_prime_project
            + d.n_beta_r2 * lateral_value * r_prime_project**2
            + d.n_r3 * r_prime_project**3
        )

        force_scale = (
            0.5
            * self.water_density_kg_m3
            * self.lpp_m
            * self.draft_m
            * speed**2
        )
        hull_wrench = BodyWrench(
            force_x_n=force_scale * x_prime,
            force_y_n=force_scale * y_prime,
            yaw_moment_nm=force_scale * self.lpp_m * n_prime,
        )

        beta_p_native = beta - self.propeller.station.x_over_lpp * r_prime_native
        wake = self.propeller.wake_law.evaluate(beta_p_native)
        propeller_load = evaluate_propeller_load(
            PropellerOperatingPoint(
                station=self.propeller.station,
                shaft_rps=shaft_rate,
                ship_surge_mps=u,
                wake_fraction=wake,
                thrust_deduction=self.propeller.thrust_deduction,
            ),
            self.propeller.open_water_curve,
            water_density_kg_m3=self.water_density_kg_m3,
            lpp_m=self.lpp_m,
        )
        propeller_wrench = aggregate_body_forces(
            (propeller_load.body_force,),
            lpp_m=self.lpp_m,
        )
        rudder_load = evaluate_mmg_rudder_load(
            self.rudder.geometry,
            self.rudder.interaction,
            RudderOperatingPoint(
                surge_mps=u,
                sway_port_midship_mps=sway_midship,
                yaw_rate_ccw_radps=yaw,
                rudder_port_rad=rudder_angle,
                propeller_kt=propeller_load.thrust_coefficient,
                propeller_advance_ratio=propeller_load.advance_ratio,
                propeller_wake_fraction=wake,
            ),
            water_density_kg_m3=self.water_density_kg_m3,
            lpp_m=self.lpp_m,
        )
        total = BodyWrench(
            force_x_n=(
                hull_wrench.force_x_n
                + propeller_wrench.force_x_n
                + rudder_load.body_wrench.force_x_n
            ),
            force_y_n=(
                hull_wrench.force_y_n
                + propeller_wrench.force_y_n
                + rudder_load.body_wrench.force_y_n
            ),
            yaw_moment_nm=(
                hull_wrench.yaw_moment_nm
                + propeller_wrench.yaw_moment_nm
                + rudder_load.body_wrench.yaw_moment_nm
            ),
        )
        return MMGForceBreakdown(
            beta_rad=beta,
            lateral_basis_value=lateral_value,
            yaw_rate_prime=r_prime_project,
            resistance_coefficient=self.resistance_curve.evaluate(speed),
            wake_fraction=wake,
            hull_wrench=hull_wrench,
            propeller_load=propeller_load,
            propeller_wrench=propeller_wrench,
            rudder_load=rudder_load,
            total_wrench=total,
        )

    def _accelerations(
        self,
        state: ShipState,
        rudder_angle_port_rad: float,
        propeller_rps: float,
    ) -> tuple[float, float, float]:
        forces = self.force_breakdown(state, rudder_angle_port_rad, propeller_rps)
        p = self.mass_properties
        mass = p.mass_kg
        x_g = p.x_g_m
        a11 = mass + p.added_mass_x_kg
        a22 = mass + p.added_mass_y_kg
        a23 = mass * x_g
        a33 = p.inertia_zg_kgm2 + mass * x_g**2 + p.added_inertia_z_kgm2

        sway_midship = state.sway_mps - x_g * state.yaw_rate_radps
        rhs_u = (
            forces.total_wrench.force_x_n
            + (mass + p.added_mass_y_kg) * sway_midship * state.yaw_rate_radps
            + x_g * mass * state.yaw_rate_radps**2
        )
        rhs_v = (
            forces.total_wrench.force_y_n
            - (mass + p.added_mass_x_kg)
            * state.surge_mps
            * state.yaw_rate_radps
        )
        rhs_r = (
            forces.total_wrench.yaw_moment_nm
            - x_g * mass * state.surge_mps * state.yaw_rate_radps
        )
        determinant = a22 * a33 - a23**2
        if determinant <= 0.0:
            raise ArithmeticError("MMG sway-yaw mass matrix is not positive definite")

        surge_dot = rhs_u / a11
        sway_midship_dot = (rhs_v * a33 - a23 * rhs_r) / determinant
        yaw_dot = (a22 * rhs_r - a23 * rhs_v) / determinant
        return surge_dot, sway_midship_dot, yaw_dot

    def _derivative(
        self,
        vector: tuple[float, float, float, float, float, float],
        rudder_angle_port_rad: float,
        propeller_rps: float,
    ) -> tuple[float, float, float, float, float, float]:
        x_e, y_n, heading, u, sway_cg, yaw = vector
        surge_dot, sway_midship_dot, yaw_dot = self._accelerations(
            ShipState(
                x_m=x_e,
                y_m=y_n,
                heading_rad=heading,
                surge_mps=u,
                sway_mps=sway_cg,
                yaw_rate_radps=yaw,
            ),
            rudder_angle_port_rad,
            propeller_rps,
        )
        x_dot = u * cos(heading) - sway_cg * sin(heading)
        y_dot = u * sin(heading) + sway_cg * cos(heading)
        sway_cg_dot = sway_midship_dot + self.mass_properties.x_g_m * yaw_dot
        return x_dot, y_dot, yaw, surge_dot, sway_cg_dot, yaw_dot

    @staticmethod
    def _add_scaled(
        state: tuple[float, ...],
        derivative: tuple[float, ...],
        scale: float,
    ) -> tuple[float, ...]:
        return tuple(
            value + scale * rate
            for value, rate in zip(state, derivative)
        )

    def step(
        self,
        state: ShipState,
        rudder_angle_rad: float,
        propeller_rps: float,
        time_step_s: float,
        environment: object | None = None,
    ) -> ShipState:
        """Advance one RK4 step; rudder angle is actual and port-positive."""
        if time_step_s <= 0.0:
            raise ValueError("time_step_s must be positive")
        if environment is not None:
            raise NotImplementedError(
                "single-screw MMG reference backend is calm-water only"
            )
        y0 = (
            float(state.x_m),
            float(state.y_m),
            float(state.heading_rad),
            float(state.surge_mps),
            float(state.sway_mps),
            float(state.yaw_rate_radps),
        )
        h = float(time_step_s)
        k1 = self._derivative(y0, rudder_angle_rad, propeller_rps)
        k2 = self._derivative(
            self._add_scaled(y0, k1, 0.5 * h),
            rudder_angle_rad,
            propeller_rps,
        )
        k3 = self._derivative(
            self._add_scaled(y0, k2, 0.5 * h),
            rudder_angle_rad,
            propeller_rps,
        )
        k4 = self._derivative(
            self._add_scaled(y0, k3, h),
            rudder_angle_rad,
            propeller_rps,
        )
        result = tuple(
            value + h * (a + 2.0 * b + 2.0 * c + d) / 6.0
            for value, a, b, c, d in zip(y0, k1, k2, k3, k4)
        )
        return ShipState(
            x_m=result[0],
            y_m=result[1],
            heading_rad=result[2] % (2.0 * pi),
            surge_mps=result[3],
            sway_mps=result[4],
            yaw_rate_radps=result[5],
        )
