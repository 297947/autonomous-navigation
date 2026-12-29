"""Unobstructed straight-line simulation only."""

import json
from math import degrees

from scripts.run_p54_trajectory_benchmark import profile_fixture
from scripts.run_p510_cargo import prepare, scenarios
from shipnav.local_planner.nmpc_tracking import RUDDER_BLEND_RAD, TrackingExperiment


def run(name="reference", offset=5.0, cycles=20, *, rudder_blend_rad=RUDDER_BLEND_RAD):
    profile = prepare(name, dict(scenarios())[name]).profile
    case = profile_fixture(profile, 12)
    solver = TrackingExperiment(profile, case["limits"], rudder_blend_rad=rudder_blend_rad)
    state = case["initial"].model_copy(update={"y_m": offset})
    current = case["current"]
    history = []
    failure = None
    for i in range(cycles):
        try:
            state, current = solver.preview(state, current)[0]
        except (RuntimeError, ValueError, ArithmeticError) as exc:
            failure = dict(cycle=i + 1, reason=str(exc))
            break
        history.append(
            dict(
                y_m=state.y_m,
                preview_error_m=solver.preview_error_m,
                rudder_deg=degrees(current.rudder_rad),
                shaft_rps=current.shaft_rps,
                iterations=solver.opti.stats()["iter_count"],
                surge_mps=state.surge_mps,
            )
        )
    return dict(
        profile=name,
        rudder_blend_rad=rudder_blend_rad,
        initial_y_m=offset,
        dt_s=1,
        horizon_s=12,
        history=history,
        failure=failure,
    )


if __name__ == "__main__":
    reports = [run(), run("large", -5.0)]
    print(json.dumps(reports, indent=2, allow_nan=False))
    if any(case["failure"] for case in reports):
        raise SystemExit(1)
