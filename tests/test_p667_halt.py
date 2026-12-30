"""Reject unsafe diagnostic reuse and check sensitivity on actual P5 domains."""

from dataclasses import fields
from types import SimpleNamespace

import pytest

pytest.importorskip("casadi")
pytest.importorskip("scipy")
from scripts.run_p663_adaptive import fixture, prepare  # noqa: E402
from shipnav.local_planner.halt_probe import multistart, nt, probe, shifted, stress  # noqa: E402


@pytest.fixture(scope="module")
def case():
    a, g, p, ass, response, channel = prepare(*fixture("slow"), 200)
    reserve = min(nt.verify(a, g, ass, p))
    return (a, g, p, ass, response, reserve), dict(
        channel=channel, tail_block=4, center_guess=True, speed_padding_mps=0.1
    )


def test_segment_probe_keeps_reserve_and_returns_no_trajectory(case):
    args, kw = case
    row = probe(args, kw, 12)
    assert row["status"] == "diagnostic_only"
    assert row["reserve_m"] == args[-1]
    assert row["slack_m"] >= row["lp_lower_m"] - 1e-5
    assert row["peak_m"] <= row["slack_m"] + 1e-5
    assert not {"states", "commands", "points"} & row.keys()
    for horizon in (0, 11, 101, 12.5):
        with pytest.raises(ValueError):
            probe(args, kw, horizon)
    with pytest.raises(ValueError):
        probe(args, kw | dict(extra_axes={(1, 2): (1, 0)}), 12)


def test_uncertainty_consumes_both_margins_without_modifying_setup(case):
    args, kw = case
    from shipnav.simulation.closed_loop_colav import SimulationSetup

    setup = SimulationSetup(**{f.name: getattr(args[0], f.name) for f in fields(SimulationSetup)})
    args = (setup, *args[1:])
    cfg = args[0].rollout_config
    result = (args[1], None, None)
    old = stress(args, kw, result, 0)
    bigger = stress(args, kw, result, 0.003)
    assert bigger["bank_m"] == pytest.approx(old["bank_m"] - 0.003)
    assert bigger["surplus_m"] == pytest.approx(-0.003)
    assert not bigger["passed"]
    assert args[0].rollout_config is cfg
    for bad in (-0.1, float("nan")):
        with pytest.raises(ValueError):
            stress(args, kw, result, bad)


def test_shift_uses_only_prior_commands():
    earlier = ((SimpleNamespace(now_s=90),), {}, (None, None, tuple(range(100))))
    assert shifted(earlier, 110) == tuple(range(20, 100)) + (99,) * 20
    for bad in (89, 90, 91.5, 190):
        with pytest.raises(ValueError):
            shifted(earlier, bad)


def test_strict_retry_stays_rejected_on_failure(case, monkeypatch):
    args, kw = case

    def fail(*a, **opts):
        assert a[-1] == args[-1]
        assert not opts["center_guess"] and opts["warm_commands"] is None
        assert "diagnostic" not in opts
        raise RuntimeError("injected failure")

    monkeypatch.setattr(nt, "_solve", fail)
    row = multistart(args, kw, None, "alternate")
    assert not row["verified"] and row["reason"] == "injected failure"
