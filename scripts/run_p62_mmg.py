"""Compare P6 symbolic dynamics to the independent P5.10 backend."""

import argparse
import json
from itertools import product
from math import radians
from pathlib import Path

import casadi as ca
import numpy as np

from scripts.run_p510_cargo import prepare, scenarios
from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.mmg_symbolic import build_symbolic_mmg
from shipnav.ship_model.model_factory import create_dynamics_model

TOL = dict(wrench=1e-7, rhs=1e-10, jacobian=1e-7, step=1e-10, rollout=1e-8)


def vector(s):
    return np.array([s.x_m, s.y_m, s.heading_rad, s.surge_mps, s.sway_mps, s.yaw_rate_radps])


def check_domain(margins):
    g = np.asarray(margins)
    if not np.isfinite(g).all() or g.min() < 0:
        raise ValueError(f"outside MMG domain: {g.ravel()}")


def compare(graph, model, profile):
    p = graph.parameters(model)
    nominal = profile.nominal_shaft_rate_rps
    maxima = dict.fromkeys(TOL, 0.0)

    def record(key, a, b):
        error = float(np.max(np.abs(np.asarray(a) - np.asarray(b))))
        if not np.isfinite(error) or error > TOL[key]:
            raise AssertionError(f"{profile.profile_id}: {key} error {error}")
        maxima[key] = max(maxima[key], error)

    points = 0
    for u, (v, r), angle, factor in product(
        (2.31, 4.17, 5.33), ((-0.18, 0.003), (0, 0), (0.18, -0.003)), (-15, 0, 15), (0.85, 1, 1.15)
    ):
        state = ShipState(
            x_m=10, y_m=-12, heading_rad=1.1, surge_mps=u, sway_mps=v, yaw_rate_radps=r
        )
        x = vector(state)
        c = [radians(angle), nominal * factor]
        dx, w, g = graph.rhs(x, c, p)
        check_domain(g)
        f = model.force_breakdown(state, *c)
        loads = (f.hull_wrench, f.propeller_wrench, f.rudder_load.body_wrench)
        record(
            "wrench", w, np.array([[a.force_x_n, a.force_y_n, a.yaw_moment_nm] for a in loads]).T
        )

        def ref(z):
            return np.array(model._derivative(tuple(z[:6]), *z[6:]))

        z = np.r_[x, c]
        record("rhs", dx.full().ravel(), ref(z))
        xf, g = graph.step(x, c, p, 0.25)
        check_domain(g)
        record("step", xf.full().ravel(), vector(model.step(state, *c, 0.25)))
        if v:
            a, b = graph.jacobian(x, c, p)
            fd = np.column_stack([(ref(z + h) - ref(z - h)) / 2e-6 for h in np.eye(8) * 1e-6])
            record("jacobian", np.hstack((a, b)), fd)
        points += 1

    for sign in (-1, 1):
        s = ShipState(x_m=0, y_m=0, heading_rad=0, surge_mps=profile.nominal_speed_mps)
        x = vector(s)
        for i in range(1, 241):
            delta = sign * radians(
                min(15, profile.rudder_max_deg, i * 0.25 * profile.rudder_rate_deg_s)
            )
            x, g = graph.step(x, [delta, nominal], p, 0.25)
            check_domain(g)
            s = model.step(s, delta, nominal, 0.25)
            wrapped = x.full().ravel()
            wrapped[2] %= 2 * np.pi
            diff = wrapped - vector(s)
            diff[2] = np.arctan2(np.sin(diff[2]), np.cos(diff[2]))
            record("rollout", diff, 0)
    return dict(points=points, shaft_rps=nominal, max_abs=maxima)


def run():
    graphs = {}
    cases = {}
    for name, design in scenarios():
        profile = prepare(name, design).profile
        model = create_dynamics_model(profile)
        size = len(model.resistance_curve.speed_mps)
        if size not in graphs:
            graphs[size] = build_symbolic_mmg(model)
        cases[name] = compare(graphs[size], model, profile)
    return dict(casadi=ca.__version__, tolerance=TOL, graphs=len(graphs), cases=cases)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--json-out", type=Path, required=True)
    args = parser.parse_args()
    args.json_out.write_text(json.dumps(run(), indent=2, allow_nan=False) + "\n")
