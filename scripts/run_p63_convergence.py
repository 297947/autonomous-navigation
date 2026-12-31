"""Paired 60 s tracking runs and a cold restart from the recorded cycle 42."""

import json
from math import asin, hypot, radians
from pathlib import Path

import casadi as ca
import numpy as np

from scripts.run_p54_trajectory_benchmark import profile_fixture
from scripts.run_p63_tracking import run
from scripts.run_p510_cargo import prepare, scenarios
from shipnav.local_planner.nmpc_tracking import RUDDER_BLEND_RAD, TrackingExperiment
from shipnav.local_planner.trajectory_planner import Actuators
from shipnav.ship_model.model_factory import create_dynamics_model

OFFSETS = dict(reference=5, large=-5, light=-5, fresh=5, small=5, speed=-5)
BASELINE = Path(__file__).resolve().parents[1] / "results/p63_tracking_60s.json"


def restart_case():
    recorded = json.loads(BASELINE.read_text())["cases"][0]
    if recorded["profile"] != "reference" or len(recorded["history"]) != 41:
        raise ValueError("missing original pre-failure history")
    profile = prepare("reference", dict(scenarios())["reference"]).profile
    case = profile_fixture(profile, 12)
    model = create_dynamics_model(profile)
    state = case["initial"].model_copy(update={"y_m": recorded["initial_y_m"]})
    for row in recorded["history"]:
        current = Actuators(radians(row["rudder_deg"]), row["shaft_rps"])
        state = model.step(state, current.rudder_rad, current.shaft_rps, 1.0)
    return profile, case["limits"], state, current


def diagnose(model, state, controls, knot):
    """Inspect the exact RK4 stages of a rejected iterate without applying it."""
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
    stages = []
    for step, (d, n) in enumerate(controls, 1):
        rates = []
        for stage, scale in enumerate((0, 0.5, 0.5, 1), 1):
            y = z + scale * rates[-1] if rates else z
            u, v, r = y[3:]
            mid = v - model.mass_properties.x_g_m * r
            speed = hypot(u, mid)
            beta_r = (
                asin(mid / speed) + model.rudder.interaction.l_r_over_lpp * r * model.lpp_m / speed
            )
            stages.append(
                dict(step=step, stage=stage, beta_r_rad=beta_r, speed_delta_mps=speed - knot)
            )
            rates.append(np.array(model._derivative(tuple(y), float(d), float(n))))
        z += np.average(rates, weights=[1, 2, 2, 1], axis=0)
    return dict(
        closest_rudder_switch=sorted(stages, key=lambda a: abs(a["beta_r_rad"]))[:2],
        max_speed_minus_knot_mps=max(a["speed_delta_mps"] for a in stages),
    )


def probe(width):
    profile, limits, state, current = restart_case()
    solver = TrackingExperiment(profile, limits, rudder_blend_rad=width)
    diagnostic = None
    try:
        solver.preview(state, current)
    except RuntimeError:
        if solver.opti.stats()["return_status"] != "Maximum_Iterations_Exceeded":
            raise
        if width == 0:
            diagnostic = diagnose(
                solver.model,
                state,
                solver.opti.debug.value(solver.controls).T,
                profile.nominal_speed_mps,
            )
    stats = solver.opti.stats()
    return dict(
        width_rad=width,
        failed_iterate=diagnostic,
        status=stats["return_status"],
        iterations=stats["iter_count"],
        max_preview_error_m=solver.preview_error_m,
    )


def summarize(case):
    h = case["history"]
    return dict(
        profile=case["profile"],
        initial_y_m=case["initial_y_m"],
        width_rad=case["rudder_blend_rad"],
        completed_s=len(h),
        failure=case["failure"],
        last_y_m=h[-1]["y_m"] if h else None,
        peak_abs_y_m=max([abs(case["initial_y_m"])] + [abs(v["y_m"]) for v in h]),
        max_preview_error_m=max((v["preview_error_m"] for v in h), default=None),
        max_success_iterations=max((v["iterations"] for v in h), default=None),
    )


def report(cases):
    return dict(
        casadi=ca.__version__,
        cycles_requested=60,
        cold_restart=[probe(w) for w in (0.0, 0.0001, 0.0005, 0.001, 0.002)],
        cases=[summarize(c) for c in cases],
    )


if __name__ == "__main__":
    results = report(
        run(name, offset, 60, rudder_blend_rad=w)
        for w in (0.0, RUDDER_BLEND_RAD)
        for name, offset in OFFSETS.items()
    )
    print(json.dumps(results, indent=2, allow_nan=False))
    if any(r["failure"] and r["width_rad"] for r in results["cases"]):
        raise SystemExit(1)
