"""Straight following preserves reserve, responsibility and causal observations."""

import pytest

pytest.importorskip("casadi")
from scripts.run_p653_following import SAT, fleet, run, straight_diagnostic  # noqa: E402
from shipnav.ship_model.model_factory import create_dynamics_model  # noqa: E402
from shipnav.simulation.following import terminal_speed_plan  # noqa: E402


def test_surge_bracket_and_forward_limit():
    own, _ = fleet.pair(*fleet.cases()["overtaking"])
    a = own.setup
    model = create_dynamics_model(a.profile)
    (points, commands), mode = terminal_speed_plan(a, model, SAT, 4.0)
    assert mode == "bracketed"
    assert 3.999 <= points[-1].state.surge_mps <= 4.0
    assert a.limits.shaft_min_rps < commands[0].shaft_rps < a.current.shaft_rps
    d = straight_diagnostic()
    assert 2.41 < d["equilibrium_mps"] < 2.42
    assert d["first_match_s"] == 431
    assert d["closure_m"] == pytest.approx(211.385, abs=0.001)


def test_predicted_pass_halts_before_execution():
    r = run(140, cycles=1)
    assert r["end_s"] == 0 and r["status"] == "review_halt"
    assert r["reason"] == "predicted pass in follow-only mode"
    assert r["trace"][0]["minimum_lead_m"] < 0
    assert tuple(r["active"]) == ("B",)


def test_early_following_does_not_see_future_slowdown():
    steady = run(400, cycles=1)
    slow = run(400, True, cycles=1)
    assert steady["trace"] == slow["trace"]
    assert steady["end_s"] == 10 and tuple(steady["active"]) == ("B",)
    row = steady["trace"][0]
    assert row["mode"] == "minimum_shaft"
    assert row["min_gap_m"] >= row["reserve_m"] > 0
    assert row["minimum_lead_m"] > 0
    assert steady["peak_m"] < 1e-8


def test_positive_gap_below_preferred_reserve_is_vetoed(monkeypatch):
    from shipnav.simulation import following

    original = following.verify
    calls = []

    def higher_reference(*args):
        gaps = original(*args)
        calls.append(min(gaps))
        return gaps if len(calls) == 1 else [calls[0] + 0.01] * len(gaps)

    monkeypatch.setattr(following, "verify", higher_reference)
    r = run(400, cycles=1)
    assert calls[0] > 0
    assert r["end_s"] == 0 and r["reason"] == "below preferred P5 reserve"
