"""P6.4 actuator timing, exact MMG replay and curved references."""

from dataclasses import replace
from math import exp, radians

import numpy as np
import pytest

from scripts.run_p54_trajectory_benchmark import profile_fixture
from scripts.run_p510_cargo import prepare, scenarios

pytest.importorskip("casadi")
from scripts.run_p64_servo import RESPONSE, route  # noqa: E402
from shipnav.local_planner.nmpc_tracking import TrackingExperiment  # noqa: E402
from shipnav.ship_model.mmg_symbolic import build_symbolic_mmg  # noqa: E402
from shipnav.ship_model.model_factory import create_dynamics_model  # noqa: E402
from shipnav.ship_model.servo_mmg import numeric_step, servo_graph  # noqa: E402


@pytest.fixture(scope="module")
def case():
    return profile_fixture(prepare(*next(scenarios())).profile, 12)


@pytest.mark.parametrize("value", [0, -1, float("nan"), float("inf")])
def test_invalid_response(value):
    with pytest.raises(ValueError):
        replace(RESPONSE, shaft_tau_s=value)


def test_servo_and_independent_reference(case):
    model = create_dynamics_model(case["profile"])
    limits = case["limits"]
    state = case["initial"]
    start = np.array([0.0, case["current"].shaft_rps])
    cmd = start + [radians(4), -0.4]
    symbolic = build_symbolic_mmg(model)
    step = servo_graph(symbolic, symbolic.parameters(model), RESPONSE, limits)
    x, actual, g = step([0, 0, 0, state.surge_mps, 0, 0], start, cmd)
    assert g.full().min() >= 0
    result, end = numeric_step(model, state, start, cmd, RESPONSE, limits)
    np.testing.assert_allclose(end, cmd + (start - cmd) * [exp(-0.5), exp(-0.25)], atol=1e-13)
    np.testing.assert_allclose(actual.full().ravel(), end, atol=1e-13)
    np.testing.assert_allclose(x.full().ravel(), list(result.model_dump().values()), atol=1e-11)
    # Midpoint holds on a fine grid with the original model.step interface.
    fine = state
    for i in range(128):
        t = (i + 0.5) / 128
        a = cmd + (start - cmd) * [exp(-t / 2), exp(-t / 4)]
        fine = model.step(fine, *a, 1 / 128)
    np.testing.assert_allclose(
        list(result.model_dump().values()), list(fine.model_dump().values()), atol=5e-5, rtol=0
    )


def test_constant_setpoint_reproduces_existing_backend(case):
    model = create_dynamics_model(case["profile"])
    a = [0.08, case["current"].shaft_rps]
    result, _ = numeric_step(model, case["initial"], a, a, RESPONSE, case["limits"])
    raw = model.step(case["initial"], *a, 1)
    np.testing.assert_allclose(
        list(result.model_dump().values()), list(raw.model_dump().values()), atol=1e-13, rtol=0
    )


@pytest.mark.parametrize("cmd", [(radians(5.1), 2.5), (0, 1.6), (0, 3.0), (float("nan"), 2.0)])
def test_replay_rejects_bounds_and_instantaneous_rate(case, cmd):
    model = create_dynamics_model(case["profile"])
    with pytest.raises(ValueError):
        numeric_step(model, case["initial"], [0, 2.5], cmd, RESPONSE, case["limits"])


def test_route_timing_and_curvature():
    s = route("s_turn", 4.5, 60)
    assert s[29][2] == pytest.approx(0.3)
    assert s[-1][2] == pytest.approx(0)
    assert s[29][0] == pytest.approx(450 * np.sin(0.3))
    assert s[-1][1] == pytest.approx(900 * (1 - np.cos(0.3)))
    assert route("straight", 4.5, 60)[-1] == (270, 0, 0)
    bends = route("bends", 4.5, 60)
    assert [bends[i][2] for i in (19, 39, 59)] == pytest.approx([0.2, 0, 0.2])


def test_timed_preview_replays_actual_response(case):
    solver = TrackingExperiment(
        case["profile"], case["limits"], response=RESPONSE, timed_route=True
    )
    args = (case["initial"], case["current"])
    path = route("arc", 4.5, 12)
    for bad in [None, path[:-1], [(0, 0, float("nan"))] * 12]:
        with pytest.raises(ValueError):
            solver.preview(*args, reference=bad)
    plan = solver.preview(*args, reference=path)
    assert len(plan) == 12 and len(solver.commands) == 12
    assert 0 < plan[0][1].rudder_rad < solver.commands[0].rudder_rad
    assert plan[-1][0].y_m > 0
    assert solver.preview_error_m < 0.01
    with pytest.raises(ValueError):
        solver.preview(*args, reference=None)
    assert not solver.commands


def test_intermediate_motion_limit(case):
    model = create_dynamics_model(case["profile"])
    limits = replace(case["limits"], max_abs_yaw_rate_radps=1e-8)
    start = [0, case["current"].shaft_rps]
    cmd = [radians(4), start[1]]
    with pytest.raises(ValueError, match="stage motion"):
        numeric_step(model, case["initial"], start, cmd, RESPONSE, limits)
    graph = build_symbolic_mmg(model)
    step = servo_graph(graph, graph.parameters(model), RESPONSE, limits)
    _, _, margins = step([0, 0, 0, 4.5, 0, 0], start, cmd)
    assert margins.full().min() < 0
