"""Optional CasADi mirror of the ahead-only single-screw MMG (ENU, SI).

Use parameters(model) for validated numeric inputs. Raw graph evaluations must
check every domain margin >= 0 and finite outputs. Heading stays unwrapped.
"""

from dataclasses import dataclass
from math import isfinite, pi
from types import SimpleNamespace

import casadi as ca

from shipnav.ship_model.mmg_rudder import _validate_parameters
from shipnav.ship_model.mmg_single_screw import MMGSingleScrewSingleRudderModel as Model
from shipnav.ship_model.propeller_open_water import OpenWaterPolynomial


def _structure(m: Model):
    if not isinstance(m, Model):
        raise TypeError("expected single-screw MMG")
    return (
        len(m.resistance_curve.speed_mps),
        len(m.propeller.open_water_curve.kt_coefficients),
        m.propeller.wake_law.kind,
        m.lateral_basis,
    )


def _values(m):
    prop = m.propeller
    curve = prop.open_water_curve
    _validate_parameters(m.rudder.geometry, m.rudder.interaction)
    if prop.station.diameter_m <= 0 or not prop.station.station_id.strip():
        raise ValueError("invalid propeller station")
    # Reuse backend validation even if a caller mutated a model attribute.
    Model(
        m.lpp_m,
        m.draft_m,
        m.water_density_kg_m3,
        m.mass_properties,
        m.hull_derivatives,
        m.resistance_curve,
        prop,
        m.rudder,
        m.lateral_basis,
    )
    values = dict(
        length=m.lpp_m,
        draft=m.draft_m,
        rho=m.water_density_kg_m3,
        deduction=prop.thrust_deduction,
        j_min=curve.j_min,
        j_max=curve.j_max,
    )
    for record in (
        m.mass_properties,
        m.hull_derivatives,
        prop.station,
        prop.wake_law,
        m.rudder.geometry,
        m.rudder.interaction,
    ):
        for key, value in vars(record).items():
            if key not in ("station_id", "rudder_id", "kind"):
                if key in values:
                    raise ValueError(f"duplicate MMG parameter {key}")
                values[key] = value
    for prefix, seq in (
        ("speed", m.resistance_curve.speed_mps),
        ("drag", m.resistance_curve.r0_prime),
        ("kt", curve.kt_coefficients),
    ):
        values.update({f"{prefix}{i}": v for i, v in enumerate(seq)})
    if not all(isfinite(v) for v in values.values()):
        raise ValueError("nonfinite MMG parameter")
    return values


@dataclass(frozen=True)
class SymbolicMMG:
    structure: tuple
    names: tuple[str, ...]
    rhs: ca.Function
    jacobian: ca.Function
    step: ca.Function

    def parameters(self, model: Model):
        if _structure(model) != self.structure:
            raise ValueError("rebuild graph for changed grid size, KT order, wake or basis")
        values = _values(model)
        return ca.DM([values[key] for key in self.names])


def _wake(p, kind, b):
    if kind == "constant":
        return p.w_p0
    if kind == "gaussian":
        return p.w_p0 * ca.exp(-p.gaussian_coefficient * b**2)
    c1 = ca.if_else(b >= 0, p.c1_positive, p.c1_negative)
    c2 = ca.if_else(b >= 0, p.c2_positive, p.c2_negative)
    return 1 - (1 - p.w_p0) * (1 + (1 - ca.exp(-c1 * ca.fabs(b))) * (c2 - 1))


def _rudder(p, beta, q, speed, delta, advance_speed, j, kt, width):
    br = beta + p.l_r_over_lpp * q
    if width:
        # Quintic smoothstep has zero first and second derivatives at both ends.
        t = ca.fmin(1, ca.fmax(0, (br / width + 1) / 2))
        weight = t**3 * (10 + t * (-15 + 6 * t))
        gamma = p.gamma_r_minus + weight * (p.gamma_r_plus - p.gamma_r_minus)
    else:
        gamma = ca.if_else(br >= 0, p.gamma_r_plus, p.gamma_r_minus)
    vr = speed * gamma * br
    root = ca.sqrt(ca.fmax(0, 1 + 8 * kt / (pi * j**2)))
    slip = 1 + p.kappa * (root - 1)
    ur = (
        p.epsilon
        * advance_speed
        * ca.if_else(ca.fabs(j) > 1e-8, ca.sqrt(p.eta * slip**2 + (1 - p.eta)), 1)
    )
    aspect = p.height_m**2 / p.area_m2
    normal = (
        0.5
        * p.rho
        * p.area_m2
        * (ur**2 + vr**2)
        * 6.13
        * aspect
        / (aspect + 2.25)
        * ca.sin(-delta - ca.atan2(vr, ur))
    )
    lateral = normal * ca.cos(delta)
    return ca.vertcat(
        p.one_minus_t_r * normal * ca.sin(delta),
        (1 + p.a_h) * lateral,
        p.length * (p.x_r_over_lpp + p.a_h * p.x_h_over_lpp) * lateral,
    )


def build_symbolic_mmg(model: Model, *, rudder_blend_rad: float = 0.0) -> SymbolicMMG:
    """Exact by default. Positive half-width smooths rudder inflow for optimization.

    Rebuild when changing the width. Load columns are hull, propeller, rudder.
    """
    if not isfinite(rudder_blend_rad) or rudder_blend_rad < 0:
        raise ValueError("invalid rudder blend half-width")
    count, order, kind, basis = structure = _structure(model)
    names = tuple(_values(model))
    params = ca.SX.sym("p", len(names))
    p = SimpleNamespace(**{key: params[i] for i, key in enumerate(names)})
    x = ca.SX.sym("x", 6)
    control = ca.SX.sym("control", 2)
    psi, u, v, r = ca.vertsplit(x[2:])
    delta, n = ca.vertsplit(control)
    mid = v - p.x_g_m * r
    speed = ca.hypot(u, mid)
    beta = ca.asin(ca.fmin(1, ca.fmax(-1, mid / speed)))
    b = beta if basis == "beta" else ca.sin(beta)
    q = r * p.length / speed

    grid = [getattr(p, f"speed{i}") for i in range(count)]
    drag = [getattr(p, f"drag{i}") for i in range(count)]
    resistance = drag[-1]
    for i in reversed(range(count - 1)):
        fraction = (speed - grid[i]) / (grid[i + 1] - grid[i])
        resistance = ca.if_else(
            speed <= grid[i + 1], drag[i] + fraction * (drag[i + 1] - drag[i]), resistance
        )
    scale = 0.5 * p.rho * p.length * p.draft * speed**2
    terms = ca.vertcat(b, q, b**3, b**2 * q, b * q**2, q**3)
    hull = scale * ca.vertcat(
        -resistance + p.x_beta_beta * b**2 + p.x_beta_r * b * q + p.x_rr * q**2 + p.x_beta4 * b**4,
        ca.dot(terms, ca.vertcat(p.y_beta, p.y_r, p.y_beta3, p.y_beta2_r, p.y_beta_r2, p.y_r3)),
        p.length
        * ca.dot(terms, ca.vertcat(p.n_beta, p.n_r, p.n_beta3, p.n_beta2_r, p.n_beta_r2, p.n_r3)),
    )

    wake = _wake(p, kind, beta + p.x_over_lpp * q)
    advance_speed = u * (1 - wake)
    j = advance_speed / (n * p.diameter_m)
    kt = OpenWaterPolynomial._evaluate(tuple(getattr(p, f"kt{i}") for i in range(order)), j)
    thrust = (1 - p.deduction) * p.rho * n**2 * p.diameter_m**4 * kt
    prop = ca.vertcat(thrust, 0, -p.y_over_lpp * p.length * thrust)
    rudder = _rudder(p, beta, q, speed, delta, advance_speed, j, kt, rudder_blend_rad)
    fx, fy, moment = ca.vertsplit(hull + prop + rudder)
    mx = p.mass_kg + p.added_mass_x_kg
    my = p.mass_kg + p.added_mass_y_kg
    coupling = p.mass_kg * p.x_g_m
    inertia = p.inertia_zg_kgm2 + coupling * p.x_g_m + p.added_inertia_z_kgm2
    det = my * inertia - coupling**2
    lateral = fy - mx * u * r
    torque = moment - coupling * u * r
    dr = (my * torque - coupling * lateral) / det
    dv = (lateral * inertia - coupling * torque) / det + p.x_g_m * dr
    du = (fx + my * mid * r + coupling * r**2) / mx
    dx = ca.vertcat(
        u * ca.cos(psi) - v * ca.sin(psi), u * ca.sin(psi) + v * ca.cos(psi), r, du, dv, dr
    )
    margins = ca.vertcat(
        u - 1e-10,
        n - 1e-10,
        speed - 1.0001e-8,
        speed - grid[0],
        grid[-1] - speed,
        wake,
        1 - 1e-12 - wake,
        j - p.j_min,
        p.j_max - j,
        det,
    )
    args = [x, control, params]
    inputs = ["x", "control", "p"]
    rhs = ca.Function(
        "mmg_rhs",
        args,
        [dx, ca.horzcat(hull, prop, rudder), margins],
        inputs,
        ["dx", "wrenches", "margins"],
    )
    jac = ca.Function(
        "mmg_jac", args, [ca.jacobian(dx, x), ca.jacobian(dx, control)], inputs, ["A", "B"]
    )
    dt = ca.SX.sym("dt")
    k1, _, g1 = rhs(*args)
    k2, _, g2 = rhs(x + dt * k1 / 2, control, params)
    k3, _, g3 = rhs(x + dt * k2 / 2, control, params)
    k4, _, g4 = rhs(x + dt * k3, control, params)
    xf = x + dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6
    step = ca.Function(
        "mmg_step",
        args + [dt],
        [xf, ca.vertcat(dt - 1e-10, g1, g2, g3, g4)],
        inputs + ["dt"],
        ["xf", "margins"],
    )
    return SymbolicMMG(structure, names, rhs, jac, step)
