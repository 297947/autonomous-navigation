"""Source-faithful model-scale MMG reference for Nelton cargo model M1102.

The parameter set is transcribed from Kołodziej's 2024 PhD thesis, Table 35,
with the CP401 propeller polynomial from Appendix 1. This is a literature
benchmark, not the project's approximately 1,000 t target vessel.

The thesis uses North-East position, clockwise heading/yaw and starboard-
positive sway/rudder. The public project interface uses ENU, CCW and
port-positive conventions; conversion is explicit at the interface boundary.

The source has an unresolved R0 sign conflict. Both branches are exposed:
- "physical_drag": use -abs(R0') in the hull surge polynomial;
- "literal_equation": apply the printed -R0' to the signed Table 35 value.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import asin, atan2, cos, exp, hypot, pi, sin, sqrt
from typing import Literal

from shipnav.schemas.navigation import ShipState

ResistanceSignMode = Literal["physical_drag", "literal_equation"]
DriftAngleSignMode = Literal["printed_eq32", "figure13_consistent"]


@dataclass(frozen=True)
class M1102Parameters:
    """Published model-scale M1102 parameter set from thesis Table 35."""

    lpp_m: float = 6.217
    breadth_m: float = 1.064
    draft_m: float = 0.324
    displacement_volume_m3: float = 1.362
    cb: float = 0.636
    x_g_m: float = -0.057
    k_zz_over_lpp: float = 0.25

    propeller_diameter_m: float = 0.2331
    propeller_position_over_lpp: float = -0.491
    propeller_rate_rps: float = 9.3
    propeller_pitch_diameter_ratio: float = 0.960
    propeller_blades: int = 4
    propeller_rotation: str = "left_handed"
    t_p: float = 0.211
    w_p0: float = 0.279
    kt_coefficients: tuple[float, ...] = (
        0.40274,
        -0.32945,
        -0.18264,
        0.21775,
        -0.10393,
    )
    kq_coefficients: tuple[float, ...] = (
        0.05797,
        -0.04782,
        -0.00262,
        0.00280,
        -0.00424,
    )

    rudder_area_m2: float = 0.0414
    rudder_height_m: float = 0.23
    rudder_position_over_lpp: float = -0.5
    rudder_rate_deg_s: float = 2.32
    rudder_max_deg: float = 35.0
    t_r: float = 0.3340
    a_h: float = 0.2933
    x_h_over_lpp: float = -0.4140
    epsilon: float = 1.1510
    kappa: float = 0.4778
    gamma_r_plus: float = 0.3160
    gamma_r_minus: float = 0.4120
    l_r_over_lpp: float = -0.5500
    eta: float = 1.0

    r0_prime_table35: float = -0.0149
    m_x_prime: float = 0.0187
    m_y_prime: float = 0.1443
    j_z_prime: float = 0.0048

    # Table 35 hull derivatives. The thesis defines v'_m = v_m/U = sin(beta).
    x_vv: float = -0.0053
    x_vr: float = -0.0820
    x_rr: float = -0.0108
    x_vvvv: float = 0.7777
    y_v: float = 0.1804
    y_r: float = 0.0517
    y_vvv: float = 0.7960
    y_vvr: float = -0.0504
    y_vrr: float = 0.2107
    y_rrr: float = 0.0133
    n_v: float = 0.0688
    n_r: float = -0.0233
    n_vvv: float = -0.2023
    n_vvr: float = -0.1367
    n_vrr: float = -0.0342
    n_rrr: float = -0.0115

    initial_speed_mps: float = 1.646
    reference_propeller_rps: float = 9.3
    reference_rudder_rate_deg_s: float = 2.32
    reference_dt_s: float = 0.01


@dataclass(frozen=True)
class M1102ForceBreakdown:
    """Dimensional forces and moments in the thesis native body convention."""

    x_h_n: float
    y_h_n: float
    n_h_nm: float
    x_p_n: float
    x_r_n: float
    y_r_n: float
    n_r_nm: float
    kt: float
    advance_ratio: float
    wake_fraction: float
    beta_rad: float
    beta_p_rad: float
    beta_r_rad: float
    rudder_normal_force_n: float


class M1102RudderActuator:
    """Rate- and angle-limited rudder actuator; angle uses project ENU sign."""

    def __init__(
        self,
        max_rate_deg_s: float = 2.32,
        max_angle_deg: float = 35.0,
        initial_angle_rad: float = 0.0,
    ) -> None:
        if max_rate_deg_s <= 0.0 or max_angle_deg <= 0.0:
            raise ValueError("rudder rate and angle limits must be positive")
        self.max_rate_rad_s = max_rate_deg_s * pi / 180.0
        self.max_angle_rad = max_angle_deg * pi / 180.0
        self.actual_angle_rad = max(
            -self.max_angle_rad,
            min(self.max_angle_rad, float(initial_angle_rad)),
        )

    def step(self, commanded_angle_rad: float, dt_s: float) -> float:
        if dt_s <= 0.0:
            raise ValueError("dt_s must be positive")
        target = max(
            -self.max_angle_rad,
            min(self.max_angle_rad, float(commanded_angle_rad)),
        )
        max_change = self.max_rate_rad_s * dt_s
        change = max(-max_change, min(max_change, target - self.actual_angle_rad))
        self.actual_angle_rad += change
        return self.actual_angle_rad


class NeltonM1102ReferenceModel:
    """Independent M1102 MMG model using the thesis-specific equations.

    Args:
        resistance_sign_mode: Explicit handling of the source's R0 sign conflict.
            "physical_drag" produces a negative zero-drift hull surge force.
            "literal_equation" applies the printed -R0' to the signed Table 35
            value and is retained only as a diagnostic branch.
        drift_angle_sign_mode: The thesis has an internal sign ambiguity: Eq. (32)
            states v_m' = sin(beta), while Fig. 13 depicts positive beta opposite
            to positive starboard sway. Both interpretations are retained explicitly.
        density_kg_m3: Arbitrary positive density used for dimensional forces.
            It cancels from the acceleration equations because model mass is
            rho*displacement volume and all added masses use the same rho.
    """

    def __init__(
        self,
        resistance_sign_mode: ResistanceSignMode = "physical_drag",
        drift_angle_sign_mode: DriftAngleSignMode = "printed_eq32",
        density_kg_m3: float = 1.0,
        parameters: M1102Parameters | None = None,
    ) -> None:
        if resistance_sign_mode not in ("physical_drag", "literal_equation"):
            raise ValueError("unknown resistance_sign_mode")
        if drift_angle_sign_mode not in ("printed_eq32", "figure13_consistent"):
            raise ValueError("unknown drift_angle_sign_mode")
        if density_kg_m3 <= 0.0:
            raise ValueError("density_kg_m3 must be positive")
        self.parameters = parameters or M1102Parameters()
        self.resistance_sign_mode = resistance_sign_mode
        self.drift_angle_sign_mode = drift_angle_sign_mode
        self.density_kg_m3 = float(density_kg_m3)

    @property
    def lpp_m(self) -> float:
        return self.parameters.lpp_m

    @property
    def rudder_rate_rad_s(self) -> float:
        return self.parameters.rudder_rate_deg_s * pi / 180.0

    def _r0_term(self) -> float:
        p = self.parameters
        if self.resistance_sign_mode == "physical_drag":
            return -abs(p.r0_prime_table35)
        return -p.r0_prime_table35

    @staticmethod
    def _polynomial(coefficients: tuple[float, ...], x: float) -> float:
        result = 0.0
        power = 1.0
        for coefficient in coefficients:
            result += coefficient * power
            power *= x
        return result

    def force_breakdown_native(
        self,
        surge_mps: float,
        sway_midship_starboard_mps: float,
        yaw_rate_clockwise_radps: float,
        rudder_starboard_rad: float,
        propeller_rps: float,
    ) -> M1102ForceBreakdown:
        """Calculate forces for the thesis native axes and sign convention."""
        p = self.parameters
        u = float(surge_mps)
        v_m = float(sway_midship_starboard_mps)
        r = float(yaw_rate_clockwise_radps)
        delta = float(rudder_starboard_rad)
        n_p = max(0.0, float(propeller_rps))

        speed = hypot(u, v_m)
        if speed < 1e-8:
            speed = 1e-8
        v_prime = max(-1.0, min(1.0, v_m / speed))
        beta_sign = (
            1.0 if self.drift_angle_sign_mode == "printed_eq32" else -1.0
        )
        beta = beta_sign * asin(v_prime)
        # Published hull derivatives are beta-basis coefficients. Equation 32
        # relates beta to midship sway v_m, so this branch derives beta from v_m.
        # The symbol glossary also calls beta a CG drift angle; that origin
        # ambiguity is retained in the source ledger rather than silently mixed.
        v_beta_prime = sin(beta)
        r_prime = r * p.lpp_m / speed

        x_h_prime = (
            self._r0_term()
            + p.x_vv * v_beta_prime**2
            + p.x_vr * v_beta_prime * r_prime
            + p.x_rr * r_prime**2
            + p.x_vvvv * v_beta_prime**4
        )
        y_h_prime = (
            p.y_v * v_beta_prime
            + p.y_r * r_prime
            + p.y_vvv * v_beta_prime**3
            + p.y_vvr * v_beta_prime**2 * r_prime
            + p.y_vrr * v_beta_prime * r_prime**2
            + p.y_rrr * r_prime**3
        )
        n_h_prime = (
            p.n_v * v_beta_prime
            + p.n_r * r_prime
            + p.n_vvv * v_beta_prime**3
            + p.n_vvr * v_beta_prime**2 * r_prime
            + p.n_vrr * v_beta_prime * r_prime**2
            + p.n_rrr * r_prime**3
        )

        rho = self.density_kg_m3
        force_scale = 0.5 * rho * p.lpp_m * p.draft_m * speed**2
        moment_scale = force_scale * p.lpp_m
        x_h = force_scale * x_h_prime
        y_h = force_scale * y_h_prime
        n_h = moment_scale * n_h_prime

        beta_p = beta - p.propeller_position_over_lpp * r_prime
        wake = p.w_p0 * exp(-4.0 * beta_p**2)
        if n_p > 1e-8:
            advance = (1.0 - wake) * u / (n_p * p.propeller_diameter_m)
            kt = self._polynomial(p.kt_coefficients, advance)
            thrust = (
                rho
                * n_p**2
                * p.propeller_diameter_m**4
                * kt
            )
        else:
            advance = 0.0
            kt = 0.0
            thrust = 0.0
        x_p = (1.0 - p.t_p) * thrust

        beta_r = beta - p.l_r_over_lpp * r_prime
        gamma_r = p.gamma_r_plus if beta_r >= 0.0 else p.gamma_r_minus
        v_r = speed * gamma_r * beta_r

        if n_p > 1e-8 and abs(advance) > 1e-8:
            induced_term = max(
                0.0,
                1.0 + 8.0 * kt / (pi * advance**2),
            )
            u_r = (
                p.epsilon
                * (1.0 - wake)
                * u
                * sqrt(
                    p.eta
                    * (
                        1.0
                        + p.kappa * (sqrt(induced_term) - 1.0)
                    ) ** 2
                    + (1.0 - p.eta)
                )
            )
        else:
            u_r = p.epsilon * (1.0 - wake) * u

        rudder_speed = hypot(u_r, v_r)
        alpha_r = delta - atan2(v_r, u_r)
        lambda_r = p.rudder_height_m**2 / p.rudder_area_m2
        f_alpha = 6.13 * lambda_r / (lambda_r + 2.25)
        normal_force = (
            0.5
            * rho
            * p.rudder_area_m2
            * rudder_speed**2
            * f_alpha
            * sin(alpha_r)
        )
        x_r = -(1.0 - p.t_r) * normal_force * sin(delta)
        y_r = -(1.0 + p.a_h) * normal_force * cos(delta)
        x_r_arm = p.rudder_position_over_lpp * p.lpp_m
        x_h_arm = p.x_h_over_lpp * p.lpp_m
        n_r = -(x_r_arm + p.a_h * x_h_arm) * normal_force * cos(delta)

        return M1102ForceBreakdown(
            x_h_n=x_h,
            y_h_n=y_h,
            n_h_nm=n_h,
            x_p_n=x_p,
            x_r_n=x_r,
            y_r_n=y_r,
            n_r_nm=n_r,
            kt=kt,
            advance_ratio=advance,
            wake_fraction=wake,
            beta_rad=beta,
            beta_p_rad=beta_p,
            beta_r_rad=beta_r,
            rudder_normal_force_n=normal_force,
        )

    def _native_accelerations(
        self,
        surge_mps: float,
        sway_midship_starboard_mps: float,
        yaw_rate_clockwise_radps: float,
        rudder_starboard_rad: float,
        propeller_rps: float,
    ) -> tuple[float, float, float]:
        p = self.parameters
        rho = self.density_kg_m3
        u = float(surge_mps)
        v_m = float(sway_midship_starboard_mps)
        r = float(yaw_rate_clockwise_radps)

        forces = self.force_breakdown_native(
            u,
            v_m,
            r,
            rudder_starboard_rad,
            propeller_rps,
        )
        x_total = forces.x_h_n + forces.x_p_n + forces.x_r_n
        y_total = forces.y_h_n + forces.y_r_n
        n_total = forces.n_h_nm + forces.n_r_nm

        mass = rho * p.displacement_volume_m3
        inertia_zg = mass * (p.k_zz_over_lpp * p.lpp_m) ** 2
        added_mass_scale = 0.5 * rho * p.lpp_m**2 * p.draft_m
        added_inertia_scale = added_mass_scale * p.lpp_m**2
        m_x = p.m_x_prime * added_mass_scale
        m_y = p.m_y_prime * added_mass_scale
        j_z = p.j_z_prime * added_inertia_scale
        x_g = p.x_g_m

        a11 = mass + m_x
        a22 = mass + m_y
        a23 = mass * x_g
        a33 = inertia_zg + mass * x_g**2 + j_z

        rhs_u = x_total + (mass + m_y) * v_m * r + x_g * mass * r**2
        rhs_v = y_total - (mass + m_x) * u * r
        rhs_r = n_total - x_g * mass * u * r

        determinant = a22 * a33 - a23**2
        if abs(determinant) < 1e-12:
            raise ArithmeticError("M1102 added-mass inertia matrix is singular")

        surge_accel = rhs_u / a11
        sway_accel = (rhs_v * a33 - a23 * rhs_r) / determinant
        yaw_accel = (a22 * rhs_r - a23 * rhs_v) / determinant
        return surge_accel, sway_accel, yaw_accel

    def _derivative_enu(
        self,
        vector: tuple[float, float, float, float, float, float],
        rudder_port_rad: float,
        propeller_rps: float,
    ) -> tuple[float, float, float, float, float, float]:
        _, _, heading_enu, u, sway_port_cg, yaw_ccw = vector
        p = self.parameters

        # Thesis native convention: North-East position, clockwise heading/yaw,
        # and starboard-positive sway/rudder. Project convention is ENU, CCW,
        # and port-positive, so the sign/heading transforms are explicit here.
        psi_ne = pi / 2.0 - heading_enu
        surge_ne = u
        sway_starboard_cg = -sway_port_cg
        yaw_cw = -yaw_ccw
        rudder_starboard = -rudder_port_rad
        sway_midship = sway_starboard_cg - yaw_cw * p.x_g_m

        surge_accel, sway_midship_accel, yaw_accel = self._native_accelerations(
            surge_ne,
            sway_midship,
            yaw_cw,
            rudder_starboard,
            propeller_rps,
        )

        sway_cg_starboard = sway_midship + yaw_cw * p.x_g_m
        north_dot = (
            surge_ne * cos(psi_ne) - sway_cg_starboard * sin(psi_ne)
        )
        east_dot = (
            surge_ne * sin(psi_ne) + sway_cg_starboard * cos(psi_ne)
        )

        # Convert native North-East / clockwise / starboard-positive rates back to ENU.
        return (
            east_dot,
            north_dot,
            -yaw_cw,
            surge_accel,
            -(sway_midship_accel + yaw_accel * p.x_g_m),
            -yaw_accel,
        )

    @staticmethod
    def _add_scaled(
        state: tuple[float, ...],
        derivative: tuple[float, ...],
        scale: float,
    ) -> tuple[float, ...]:
        return tuple(value + scale * rate for value, rate in zip(state, derivative))

    def step(
        self,
        state: ShipState,
        rudder_angle_rad: float,
        propeller_rps: float,
        time_step_s: float,
        environment: object | None = None,
    ) -> ShipState:
        """Advance one RK4 step; rudder input is actual angle, port-positive."""
        if time_step_s <= 0.0:
            raise ValueError("time_step_s must be positive")
        if environment is not None:
            raise NotImplementedError(
                "M1102 reference model is calm-water only; environmental forcing is not implemented"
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
        f1 = self._derivative_enu(y0, rudder_angle_rad, propeller_rps)
        f2 = self._derivative_enu(
            self._add_scaled(y0, f1, 0.5 * h),
            rudder_angle_rad,
            propeller_rps,
        )
        f3 = self._derivative_enu(
            self._add_scaled(y0, f2, 0.5 * h),
            rudder_angle_rad,
            propeller_rps,
        )
        f4 = self._derivative_enu(
            self._add_scaled(y0, f3, h),
            rudder_angle_rad,
            propeller_rps,
        )
        y1 = tuple(
            value
            + h
            * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
            / 6.0
            for value, k1, k2, k3, k4 in zip(y0, f1, f2, f3, f4)
        )
        return ShipState(
            x_m=y1[0],
            y_m=y1[1],
            heading_rad=y1[2] % (2.0 * pi),
            surge_mps=y1[3],
            sway_mps=y1[4],
            yaw_rate_radps=y1[5],
        )
