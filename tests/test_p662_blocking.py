"""Blocked commands must preserve the full independent verification grid."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

pytest.importorskip("casadi")
from scripts.run_p653_following import run  # noqa: E402
from scripts.run_p662_blocking import (  # noqa: E402
    ENCOUNTER_CONFIG,
    ENVELOPE,
    SAT,
    Channel,
    EncounterAssessor,
    fixture,
    nt,
    snapshot,
)


def test_grid():
    ids = nt.move_indices(100, 8)
    assert ids[:12] == list(range(12))
    assert ids[12:] == [i for i in range(12, 23) for _ in range(8)]
    assert nt.move_indices(100, 1) == list(range(100))
    assert nt.move_indices(99, 8) == ids[:-1]
    for bad in [False, 0, -1, 2.5]:
        with pytest.raises(ValueError):
            nt.move_indices(100, bad)


def test_requires_channel():
    with pytest.raises(ValueError, match="requires 100 s channel"):
        run(400, cycles=1, hybrid_width_m=200, long_preview=True)


@pytest.mark.parametrize("name", ["missing", "intrusion"])
def test_review_before_solve(name, monkeypatch):
    monkeypatch.setattr(nt, "_solve", lambda *args, **kwargs: pytest.fail("unexpected solve"))
    assert snapshot(name, 200, 8)["status"] == "review"


@pytest.fixture(scope="module")
def slow_seed():
    setup, target = fixture("slow")
    a = SimpleNamespace(**setup)
    plan = nt.tp.plan_local_trajectories(
        **setup, contacts=(target,), assessor=EncounterAssessor(ENCOUNTER_CONFIG)
    )
    plan = nt.select_independent(plan, a, (target,), a.now_s, ENVELOPE)
    guide = next(
        c.rollout for c in plan.candidates if c.intent.candidate_id == plan.preferred_candidate_id
    )
    return (
        a,
        guide,
        (target.path, *nt.alternatives(target.path, ENVELOPE)),
        plan.encounters.assessments[0],
        SAT,
        Channel.from_setup(a, 200),
    )


def test_full_replay(slow_seed):
    points, cmd, metrics = nt.channel_preview(*slow_seed)
    assert len(cmd) == 100 and len(points) == 101 and metrics["moves"] == 23
    for i in range(12, 100, 8):
        assert all(c == cmd[i] for c in cmd[i : i + 8])
    assert metrics["min_gap_m"] >= metrics["reserve_m"] > 0
    assert metrics["bank_m"] >= 0
    assert [p.time_s for p in points] == [slow_seed[0].now_s + i for i in range(101)]


def test_veto_mismatched_geometry_and_worse_gap(slow_seed, monkeypatch):
    *args, channel = slow_seed
    with pytest.raises(ValueError, match="does not match"):
        nt.channel_preview(*args, replace(channel, heading=0.5))
    monkeypatch.setattr(nt, "_solve", lambda *a, **kw: (slow_seed[1], 1, ()))
    with pytest.raises(ValueError, match="reserve veto"):
        nt.channel_preview(*slow_seed, floor=1000.0)


def test_centered_crossing_keeps_original_seed():
    row = snapshot("cross", 340, 4, center_guess=True)
    assert row["status"] == "verified_preview"
    assert row["moves"] == 34 and row["samples"] == 101
    assert row["seed_peak_m"] > row["peak_m"]
    assert row["bank_m"] >= 0 and row["min_gap_m"] >= row["reserve_m"] > 0
