"""Offline line and timed route tracking experiment. No traffic, chart or execution interface."""

from math import cos, isfinite, radians, sin

import casadi as ca
import numpy as np

from shipnav.local_planner.channel import Channel
from shipnav.local_planner.trajectory_planner import Actuators, ResearchLimits, _motion_reason
from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.mmg_symbolic import build_symbolic_mmg
from shipnav.ship_model.model_factory import create_dynamics_model
from shipnav.ship_model.servo_mmg import ServoResponse, numeric_step, servo_graph
from shipnav.ship_model.vessel_profile import VesselProfile

# Optimizer only. Independent replay always uses the unmodified numeric backend.
RUDDER_BLEND_RAD = 1e-3


class TrackingExperiment:
    """Single shooting with one-second holds on actual values or servo setpoints."""

    def __init__(
        self,
        profile: VesselProfile,
        limits: ResearchLimits,
        origin=(0.0, 0.0),
        heading=0.0,
        steps=12,
        *,
        rudder_blend_rad=RUDDER_BLEND_RAD,
        response: ServoResponse | None = None,
        timed_route=False,
        guided=False,
        channel: Channel | None = None,
        timeout_s=None,
    ):
        if (
            profile.profile_id != limits.profile_id
            or profile.navigation_geometry is None
            or not profile.rudder_max_deg
            or not profile.rudder_rate_deg_s
            or limits.rudder_max_rad > radians(profile.rudder_max_deg)
            or limits.rudder_rate_radps > radians(profile.rudder_rate_deg_s)
            or profile.navigation_geometry.loading_id != limits.loading_id
            or limits.shaft_min_rps <= 0
            or not profile.nominal_speed_mps
            or not profile.nominal_shaft_rate_rps
            or not limits.shaft_min_rps <= profile.nominal_shaft_rate_rps <= limits.shaft_max_rps
            or not limits.ground_speed_min_mps
            <= profile.nominal_speed_mps
            <= limits.ground_speed_max_mps
            or not all(isfinite(t) for t in (*origin, heading))
            or len(origin) != 2
            or type(steps) is not int
            or steps < 2
        ):
            raise ValueError("invalid tracking case")
        if timeout_s is not None and not (isfinite(timeout_s) and timeout_s > 0):
            raise ValueError("invalid solver timeout")
        self.channel = channel
        if channel and channel.speed_bound_mps < limits.ground_speed_max_mps:
            raise ValueError("channel speed buffer too small")
        self.model = create_dynamics_model(profile)
        graph = build_symbolic_mmg(self.model, rudder_blend_rad=rudder_blend_rad)
        p = graph.parameters(self.model)
        self.limits = limits
        self.response = response
        self.commands = ()
        if response:
            integrate = servo_graph(graph, p, response, limits)
            peak = response.peak_change(limits)
        self.rudder_blend_rad = rudder_blend_rad
        self.preview_error_m = None
        positions = []
        self._guess = None
        self.opti = o = ca.Opti()
        self.initial = o.parameter(6)
        self.previous = o.parameter(2)
        self.controls = o.variable(2, steps)
        self.route = o.parameter(3, steps) if timed_route else None
        self.guide = o.parameter(2, steps) if guided else None
        x = self.initial
        last = self.previous
        cost = 0
        for i in range(steps):
            c = self.controls[:, i]
            change = c - last
            o.subject_to(o.bounded(-limits.rudder_max_rad, c[0], limits.rudder_max_rad))
            o.subject_to(o.bounded(limits.shaft_min_rps, c[1], limits.shaft_max_rps))
            if response:
                if not response.saturated:
                    o.subject_to(o.bounded(-peak, change, peak))
                x, c, g = integrate(x, last, c)
                change = c - last
            else:
                o.subject_to(
                    o.bounded(-limits.rudder_rate_radps, change[0], limits.rudder_rate_radps)
                )
                o.subject_to(o.bounded(-limits.shaft_rate_rps2, change[1], limits.shaft_rate_rps2))
                x, g = graph.step(x, c, p, 1.0)
            if channel:
                channel.constrain(o, x, ca)
            positions.append(x[:2])
            o.subject_to(g >= 0)
            speed2 = x[3] ** 2 + x[4] ** 2
            o.subject_to(
                o.bounded(limits.ground_speed_min_mps**2, speed2, limits.ground_speed_max_mps**2)
            )
            o.subject_to(o.bounded(-limits.max_abs_sway_mps, x[4], limits.max_abs_sway_mps))
            o.subject_to(
                o.bounded(-limits.max_abs_yaw_rate_radps, x[5], limits.max_abs_yaw_rate_radps)
            )
            if timed_route:
                east, north, heading = ca.vertsplit(self.route[:, i])
                dx, dy = x[0] - east, x[1] - north
                cross = dy * ca.cos(heading) - dx * ca.sin(heading)
                along = dx * ca.cos(heading) + dy * ca.sin(heading)
            else:
                cross = (x[1] - origin[1]) * cos(heading) - (x[0] - origin[0]) * sin(heading)
            tracking = (cross / 5) ** 2 + 40 * (1 - ca.cos(x[2] - heading))
            if timed_route:
                tracking += (along / 10) ** 2
            tracking += 2 * (ca.sqrt(speed2) - profile.nominal_speed_mps) ** 2
            cost += (4 if i == steps - 1 else 1) * tracking + 0.5 * c[0] ** 2
            cost += 0.04 * (change[0] / limits.rudder_rate_radps) ** 2
            cost += 0.1 * (change[1] / limits.shaft_rate_rps2) ** 2
            cost += 2 * (c[1] / profile.nominal_shaft_rate_rps - 1) ** 2
            if guided:
                if response and response.saturated:
                    cost += 0.02 * ca.sumsqr((self.controls[:, i] - last) / peak)
                cost += 10 * ((c[0] - self.guide[0, i]) / limits.rudder_rate_radps) ** 2
                cost += 10 * ((c[1] - self.guide[1, i]) / limits.shaft_rate_rps2) ** 2
            last = c
        o.subject_to(graph.rhs(x, last, p)[2] >= 0)
        self._positions = ca.horzcat(*positions)
        o.minimize(cost)
        o.solver(
            "ipopt",
            {"print_time": False},
            {
                "print_level": 0,
                "sb": "yes",
                "max_iter": 100,
                **({"max_wall_time": float(timeout_s)} if timeout_s is not None else {}),
                "tol": 1e-8,
                "bound_relax_factor": 0.0,
            },
        )

    def preview(
        self, state: ShipState, current: Actuators, *, reference=None, guide=None
    ) -> tuple[tuple[ShipState, Actuators], ...]:
        """Return the numerically replayed preview. Any failure aborts this offline run."""
        self.preview_error_m = None
        self.commands = ()
        if self.channel and not self.channel.margin(state) >= 0:
            raise ValueError("initial channel violation")
        if self.guide is not None:
            values = np.asarray(guide, dtype=float)
            if values.shape != (self.controls.size2(), 2) or not np.isfinite(values).all():
                raise ValueError("invalid actuator guide")
            self.opti.set_value(self.guide, values.T)
        elif guide is not None:
            raise ValueError("actuator guide disabled")
        if self.route is not None:
            ref = np.asarray(reference, dtype=float)
            if ref.shape != (self.controls.size2(), 3) or not np.isfinite(ref).all():
                raise ValueError("expected finite east, north, heading rows for entire horizon")
            self.opti.set_value(self.route, ref.T)
        elif reference is not None:
            raise ValueError("timed route disabled")
        reason = _motion_reason(state, current, self.limits)
        if reason:
            raise ValueError(reason)
        self.model.force_breakdown(state, current.rudder_rad, current.shaft_rps)
        o = self.opti
        o.set_value(
            self.initial,
            [
                state.x_m,
                state.y_m,
                state.heading_rad,
                state.surge_mps,
                state.sway_mps,
                state.yaw_rate_radps,
            ],
        )
        prior = [current.rudder_rad, current.shaft_rps]
        o.set_value(self.previous, prior)
        guess = (
            self._guess if self._guess is not None else np.tile(prior, (self.controls.size2(), 1)).T
        )
        self._guess = None
        if self.response and self.response.saturated and guide is not None:
            guess = values.T
        o.set_initial(self.controls, guess)
        sol = o.solve()
        values = sol.value(self.controls).T
        if not sol.stats()["success"] or not np.isfinite(values).all():
            raise RuntimeError("invalid IPOPT solution")
        replayed = self.replay(state, current, values)
        xy = np.array([(s.x_m, s.y_m) for s, _ in replayed])
        difference = sol.value(self._positions).T - xy
        if not np.isfinite(difference).all():
            raise RuntimeError("nonfinite tracking prediction")
        self.preview_error_m = float(np.max(np.linalg.norm(difference, axis=1)))
        self._guess = np.vstack((values[1:], values[-1])).T
        self.commands = tuple(Actuators(float(d), float(n)) for d, n in values)
        return replayed

    def replay(self, state, current, values):
        states = []
        limits = self.limits
        for delta, n in values:
            c = Actuators(float(delta), float(n))
            if self.response:
                state, actual = numeric_step(
                    self.model,
                    state,
                    [current.rudder_rad, current.shaft_rps],
                    [delta, n],
                    self.response,
                    limits,
                )
                c = Actuators(*actual)
            else:
                if (
                    abs(c.rudder_rad - current.rudder_rad) > limits.rudder_rate_radps
                    or abs(c.shaft_rps - current.shaft_rps) > limits.shaft_rate_rps2
                    or _motion_reason(state, c, limits)
                ):
                    raise ValueError("invalid actuator transition or state")
                state = self.model.step(state, c.rudder_rad, c.shaft_rps, 1.0)
            reason = _motion_reason(state, c, limits)
            if reason:
                raise ValueError(reason)
            self.model.force_breakdown(state, c.rudder_rad, c.shaft_rps)
            if self.channel and not self.channel.margin(state) >= 0:
                raise ValueError("numeric channel violation")
            states.append((state, c))
            current = c
        return tuple(states)
