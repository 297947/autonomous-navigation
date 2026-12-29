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
