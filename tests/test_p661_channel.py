"""Hard bank constraints and numeric support checks."""

from dataclasses import replace
from math import atan2, pi

import pytest

pytest.importorskip("casadi")
from scripts.run_p661_channel import SAT, Channel, TrackingExperiment, edge_trial, fleet, run  # noqa: E402


def setup_case():
    return fleet.pair(*fleet.cases()["overtaking"])[0].setup


def test_rotated_hull_and_offset():
    a = setup_case()
    ch = replace(Channel.from_setup(a, 100), start=(10.0, 5.0), heading=pi / 2)
    state = a.initial.model_copy(update={"x_m": 10.0, "y_m": 15.0, "heading_rad": pi / 2})
    assert ch.margin(state) == pytest.approx(ch.disk_limit)
    angle = atan2(ch.hull.length_overall_m, ch.hull.maximum_beam_m)
    rotated = state.model_copy(update={"heading_rad": pi / 2 + angle})
    assert ch.margin(rotated) == pytest.approx(
        ch.disk_limit - ch.hull.bounding_radius_m * ch.heading_error_rad
    )
    offset = replace(ch, hull=ch.hull.model_copy(update={"reference_offset_bound_m": 2.0}))
    assert offset.margin(rotated) == pytest.approx(ch.margin(rotated) - 2.0)
    assert offset.margin(rotated.model_copy(update={"x_m": -20.0})) < 0


@pytest.mark.parametrize("width", [float("nan"), float("inf"), 0, 50])
def test_impossible_width(width):
    with pytest.raises(ValueError):
        Channel.from_setup(setup_case(), width)


def test_initial_state_and_replay_veto():
    a = setup_case()
    solver = TrackingExperiment(
        a.profile, a.limits, steps=3, response=SAT, channel=Channel.from_setup(a, 60)
    )
    outside = a.initial.model_copy(update={"y_m": 2.0})
    with pytest.raises(ValueError, match="initial channel"):
        solver.preview(outside, a.current)
    assert not solver.commands
    with pytest.raises(ValueError, match="numeric channel"):
        solver.replay(outside, a.current, [(0.0, a.current.shaft_rps)])


def test_active_bank():
    result = edge_trial()
    assert result["unconstrained"]["min_margin_m"] < 0
    assert result["constrained"]["min_margin_m"] >= 0


def test_temporary_prefix_requires_verification():
    r = run(140, cycles=1, hybrid_width_m=200, channel_nmpc=True)
    assert r["end_s"] == 0 and r["status"] == "review_halt"
    assert r["trace"][0]["temporary"]["veto"] == "predicted pass in follow-only mode"


def test_temporary_reuses_verified_following_and_bank_gate(monkeypatch):
    from types import SimpleNamespace

    from shipnav.simulation import hybrid_traffic as ht

    a = setup_case()
    obs = SimpleNamespace(
        encounter=ht.EncounterType.OVERTAKING, own_responsibility=ht.Responsibility.GIVE_WAY
    )
    straight = SimpleNamespace(
        intent=SimpleNamespace(candidate_id="hold", heading_offset_rad=0.0), rollout=()
    )
    plan = SimpleNamespace(
        encounters=SimpleNamespace(assessments=[obs]),
        candidates=[straight],
        preferred_candidate_id="hold",
        ranked_candidate_ids=["hold"],
    )
    ctrl = SimpleNamespace(
        channel=Channel.from_setup(a, 200),
        long_preview=False,
        hybrid_width_m=200,
        lateral_started=False,
        solver=SimpleNamespace(model=None),
        response=SAT,
    )

    def veto(*args):
        raise ValueError("minimum shaft sustains closing")

    def verified_follow(a, model, response, plan, paths, trial):
        trial.update(min_gap_m=12.0, reserve_m=10.0)
        return None, (SimpleNamespace(state=a.initial),), ()

    monkeypatch.setattr(ht, "match_screen", veto)
    monkeypatch.setattr(ht, "verify", lambda *args: [10.0])
    monkeypatch.setattr(ht, "follow", verified_follow)
    row = {}
    ht.select(ctrl, a, plan, [None], row)
    assert row["mode"] == "temporary" and row["bank_m"] > 0 and not ctrl.lateral_started
    outside = replace(a, initial=a.initial.model_copy(update={"y_m": 95.0}))
    with pytest.raises(ValueError, match="no verified lateral"):
        ht.select(ctrl, outside, plan, [None], {})
