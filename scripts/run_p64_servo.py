"""Timed straight and constant-curvature ENU tracking, without traffic."""

import json
from math import cos, degrees, hypot, sin
from time import perf_counter

import casadi as ca
import numpy as np

from scripts.run_p54_trajectory_benchmark import profile_fixture
from scripts.run_p510_cargo import prepare, scenarios
from shipnav.local_planner.nmpc_tracking import TrackingExperiment
from shipnav.ship_model.servo_mmg import ServoResponse

RESPONSE = ServoResponse(2.0, 4.0, "P6.4 synthetic lag sensitivity, not vessel measurements")
CURVES = {"straight": (0, 0, 0), "arc": (1, 1, 1), "s_turn": (1, -1, -1), "bends": (1, -1, 1)}
RADIUS = 450.0


def route(kind, speed, count):
    """1 s timed samples. S changes sign at 30 s, bends at 20 and 40 s."""
    x = y = psi = 0.0
    points = []
    for i in range(count):
        sign = CURVES[kind][min(i // (30 if kind == "s_turn" else 20), 2)]
        if sign:
            angle = psi + sign * speed / RADIUS
            x += sign * RADIUS * (sin(angle) - sin(psi))
            y += sign * RADIUS * (cos(psi) - cos(angle))
            psi = angle
        else:
            x += speed * cos(psi)
            y += speed * sin(psi)
        points.append((x, y, psi))
    return points


def run(name, kind, horizon, servo=True, cycles=60):
    profile = prepare(name, dict(scenarios())[name]).profile
    case = profile_fixture(profile, horizon)
    response = RESPONSE if servo else None
    solver = TrackingExperiment(
        profile, case["limits"], steps=horizon, response=response, timed_route=True
    )
    path = route(kind, profile.nominal_speed_mps, cycles + horizon)
    state = case["initial"]
    current = case["current"]
    trace = []
    failure = None
    for i in range(cycles):
        t = perf_counter()
        try:
            future = solver.preview(state, current, reference=path[i : i + horizon])
        except (ValueError, RuntimeError, ArithmeticError) as exc:
            failure = dict(cycle=i + 1, reason=str(exc))
            break
        elapsed = perf_counter() - t
        state, actual = future[0]
        cmd = solver.commands[0]
        x, y, heading = path[i]
        dx, dy = state.x_m - x, state.y_m - y
        trace.append(
            dict(
                cross_m=dy * cos(heading) - dx * sin(heading),
                distance_m=hypot(dx, dy),
                rudder_deg=degrees(actual.rudder_rad),
                shaft_rps=actual.shaft_rps,
                rudder_rate_deg_s=degrees(abs(cmd.rudder_rad - current.rudder_rad))
                / (response.rudder_tau_s if response else 1),
                shaft_rate_rps2=abs(cmd.shaft_rps - current.shaft_rps)
                / (response.shaft_tau_s if response else 1),
                preview_error_m=solver.preview_error_m,
                elapsed_s=elapsed,
            )
        )
        current = actual
    result = dict(
        profile=name,
        kind=kind,
        horizon_s=horizon,
        servo=servo,
        completed_s=len(trace),
        failure=failure,
    )
    if trace:
        result.update({f"max_{k}": max(abs(v[k]) for v in trace) for k in trace[0]})
        result.update(
            final_cross_m=trace[-1]["cross_m"],
            rms_cross_m=float(np.sqrt(np.mean([v["cross_m"] ** 2 for v in trace]))),
            median_elapsed_s=float(np.median([v["elapsed_s"] for v in trace])),
        )
    return result


CASES = [("reference", k, 12, True) for k in CURVES] + [
    ("reference", "s_turn", 8, True),
    ("reference", "s_turn", 16, True),
    ("small", "s_turn", 12, True),
    ("large", "s_turn", 12, True),
    ("reference", "s_turn", 12, False),
]


def report(rows):
    return dict(
        casadi=ca.__version__,
        response=vars(RESPONSE),
        radius_m=RADIUS,
        cycles=60,
        dt_s=1,
        cases=rows,
    )


if __name__ == "__main__":
    rows = [run(*c) for c in CASES]
    print(json.dumps(report(rows), indent=2, allow_nan=False))
    if any(r["failure"] for r in rows):
        raise SystemExit(1)
