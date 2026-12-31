"""Offline tracking only. No shipping traffic or chart safety assertions."""

from dataclasses import replace

import pytest

from scripts.run_p54_trajectory_benchmark import profile_fixture
from scripts.run_p510_cargo import prepare, scenarios

pytest.importorskip("casadi")
from shipnav.local_planner.nmpc_tracking import TrackingExperiment  # noqa: E402


@pytest.fixture(scope="module")
def case():
    return profile_fixture(prepare(*next(scenarios())).profile, 12)


def test_limits_must_match(case):
    for limits in (
        replace(case["limits"], profile_id="other"),
        replace(case["limits"], rudder_max_rad=1.2),
    ):
        with pytest.raises(ValueError):
            TrackingExperiment(case["profile"], limits)


def test_replay_rejects_rate_violation(case):
    solver = TrackingExperiment(case["profile"], case["limits"])
    c = case["current"]
    for u in ((0.1, c.shaft_rps), (0, c.shaft_rps - 0.3)):
        with pytest.raises(ValueError, match="transition"):
            solver.replay(case["initial"], c, [u])


def test_preview_and_invalid_state(case):
    solver = TrackingExperiment(case["profile"], case["limits"])
    state = case["initial"].model_copy(update={"y_m": 5.0})
    preview = solver.preview(state, case["current"])
    assert len(preview) == 12
    assert abs(preview[-1][0].y_m) < 5
    with pytest.raises(ValueError):
        solver.preview(state.model_copy(update={"surge_mps": 8.0}), case["current"])


def test_cycle_42_restart_and_exact_replay():
    from scripts.run_p63_convergence import restart_case

    profile, limits, state, current = restart_case()
    assert state.y_m == pytest.approx(-0.02604858, abs=1e-6)
    solver = TrackingExperiment(profile, limits)
    preview = solver.preview(state, current)
    assert len(preview) == 12
    assert solver.preview_error_m < 0.01
    for replayed, c in preview:
        state = solver.model.step(state, c.rudder_rad, c.shaft_rps, 1.0)
        assert replayed == state


def test_switch_derivatives_and_unchanged_outer_branches(case):
    import numpy as np

    from shipnav.ship_model.mmg_symbolic import build_symbolic_mmg
    from shipnav.ship_model.model_factory import create_dynamics_model

    model = create_dynamics_model(case["profile"])
    raw = build_symbolic_mmg(model)
    blend = build_symbolic_mmg(model, rudder_blend_rad=0.001)
    p = raw.parameters(model)
    c = [0.1, 2.5]
    for v in (-0.1, 0.1, 0.0):
        x = [0, 0, 0, 4.17, v, 0]
        np.testing.assert_allclose(
            blend.rhs(x, c, p)[0], raw.rhs(x, c, p)[0], rtol=1e-12, atol=1e-13
        )

    x = [0, 0, 0, 4.17, 0, 0]

    def slope(dv):
        return (blend.rhs([0, 0, 0, 4.17, dv, 0], c, p)[0] - blend.rhs(x, c, p)[0]) / dv

    jac = blend.jacobian(x, c, p)[0][:, 4]
    for h in (-1e-8, 1e-8):
        np.testing.assert_allclose(slope(h), jac, atol=1e-7)
    for bad in (-1.0, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            build_symbolic_mmg(model, rudder_blend_rad=bad)
