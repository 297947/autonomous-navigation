"""One-second held setpoints, continuous first-order rudder and shaft states."""

from dataclasses import dataclass
from math import expm1, isfinite, tau

import casadi as ca
import numpy as np

from shipnav.schemas.navigation import ShipState


@dataclass(frozen=True)
class ServoResponse:
    rudder_tau_s: float
    shaft_tau_s: float
    source: str
    saturated: bool = False

    def __post_init__(self):
        if not self.source.strip() or not all(
            isfinite(t) and t > 0 for t in (self.rudder_tau_s, self.shaft_tau_s)
        ):
            raise ValueError("positive actuator time constants and source required")

    def gain(self, seconds):
        return np.array([-expm1(-seconds / t) for t in (self.rudder_tau_s, self.shaft_tau_s)])

    def peak_change(self, limits):
        # The maximum derivative of a held first-order response occurs at t=0.
        return np.array(
            [
                self.rudder_tau_s * limits.rudder_rate_radps,
                self.shaft_tau_s * limits.shaft_rate_rps2,
            ]
        )


def _slew(start, cmd, seconds, response, limits, symbolic):
    """Exact held-setpoint response to a rate-saturated first-order servo."""
    ops = ca if symbolic else np
    absolute = ca.fabs if symbolic else np.abs
    values = []
    for i, (time_constant, rate) in enumerate(
        (
            (response.rudder_tau_s, limits.rudder_rate_radps),
            (response.shaft_tau_s, limits.shaft_rate_rps2),
        )
    ):
        error = cmd[i] - start[i]
        ramp = ops.fmin(seconds, ops.fmax(0, absolute(error) / rate - time_constant))
        at_switch = start[i] + ops.sign(error) * rate * ramp
        values.append(cmd[i] + (at_switch - cmd[i]) * ops.exp((ramp - seconds) / time_constant))
    return ca.vertcat(*values) if symbolic else np.array(values)


def servo_graph(graph, p, response, limits):
    """CasADi RK4 using exact actuator values at 0, 0.5 and 1 seconds."""
    x = ca.SX.sym("x", 6)
    start = ca.SX.sym("start", 2)
    cmd = ca.SX.sym("cmd", 2)
    mid = start + response.gain(0.5) * (cmd - start)
    end = start + response.gain(1) * (cmd - start)
    if response.saturated:
        mid = _slew(start, cmd, 0.5, response, limits, True)
        end = _slew(start, cmd, 1.0, response, limits, True)
    margins = []

    def rate(y, c):
        dx, _, g = graph.rhs(y, c, p)
        speed2 = y[3] ** 2 + y[4] ** 2
        margins.extend(
            [
                g,
                speed2 - limits.ground_speed_min_mps**2,
                limits.ground_speed_max_mps**2 - speed2,
                limits.max_abs_sway_mps**2 - y[4] ** 2,
                limits.max_abs_yaw_rate_radps**2 - y[5] ** 2,
            ]
        )
        return dx

    k1 = rate(x, start)
    k2 = rate(x + 0.5 * k1, mid)
    k3 = rate(x + 0.5 * k2, mid)
    k4 = rate(x + k3, end)
    xf = x + (k1 + 2 * k2 + 2 * k3 + k4) / 6
    return ca.Function("servo_step", [x, start, cmd], [xf, end, ca.vertcat(*margins)])


def numeric_step(model, state, start, cmd, response, limits):
    """Independent RK4 replay with the exact numeric force law. No saturation."""
    start = np.asarray(start, dtype=float)
    cmd = np.asarray(cmd, dtype=float)
    if start.shape != (2,) or cmd.shape != (2,) or not np.isfinite([start, cmd]).all():
        raise ValueError("invalid actuators")
    for delta, n in (start, cmd):
        if (
            abs(delta) > limits.rudder_max_rad
            or not limits.shaft_min_rps <= n <= limits.shaft_max_rps
        ):
            raise ValueError("actuator bound")
    if not response.saturated and np.any(abs(cmd - start) > response.peak_change(limits)):
        raise ValueError("actuator peak rate")
    z = np.array(
        [
            state.x_m,
            state.y_m,
            state.heading_rad,
            state.surge_mps,
            state.sway_mps,
            state.yaw_rate_radps,
        ]
    )

    def check_motion(y):
        if (
            not np.isfinite(y).all()
            or not limits.ground_speed_min_mps
            <= np.hypot(y[3], y[4])
            <= limits.ground_speed_max_mps
            or abs(y[4]) > limits.max_abs_sway_mps
            or abs(y[5]) > limits.max_abs_yaw_rate_radps
        ):
            raise ValueError("stage motion limit")

    rates = []
    for t in (0.0, 0.5, 0.5, 1.0):
        y = z + t * rates[-1] if rates else z
        actual = start + response.gain(t) * (cmd - start)
        if response.saturated:
            actual = _slew(start, cmd, t, response, limits, False)
        check_motion(y)
        rates.append(np.asarray(model._derivative(tuple(y), *actual)))
    z += np.average(rates, axis=0, weights=[1, 2, 2, 1])
    check_motion(z)
    result = ShipState(
        x_m=z[0],
        y_m=z[1],
        heading_rad=z[2] % tau,
        surge_mps=z[3],
        sway_mps=z[4],
        yaw_rate_radps=z[5],
    )
    model.force_breakdown(result, *actual)
    return result, actual
