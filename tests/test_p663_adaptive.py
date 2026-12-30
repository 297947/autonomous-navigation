"""Warm starts must not bypass the current planning and validation cycle."""

from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("casadi")
from scripts.run_p663_adaptive import SAT, fixture, nt, run  # noqa: E402
from shipnav.local_planner.adaptive_preview import PreviousPreview, schedule, shooting_guess  # noqa: E402
from shipnav.ship_model.model_factory import create_dynamics_model  # noqa: E402
from shipnav.simulation import hybrid_traffic as ht  # noqa: E402


def test_shift_and_invalidation():
    a = SimpleNamespace(**fixture("slow")[0])
    point = nt.tp.RolloutPoint(10.0, a.initial, (4.5, 0.0), a.current)
    commands = tuple(replace(a.current, rudder_rad=i * 0.001) for i in range(100))
    saved = PreviousPreview.after("B", (point,) * 101, commands, 10)
    assert saved.shifted == commands[10:] + (commands[-1],) * 10
    assert not saved.matches(a, "B")
    a.now_s = 10.0
    assert saved.matches(a, "B") and not saved.matches(a, "C")
    a.current = commands[1]
    assert not saved.matches(a, "B")
    a.current = point.actuators
    a.initial = a.initial.model_copy(update={"x_m": 1.0})
    assert not saved.matches(a, "B")
    with pytest.raises(ValueError):
        PreviousPreview.after("B", (point,) * 101, commands, 0)


def test_guess_respects_holds_rates_and_heading_continuity():
    a = SimpleNamespace(**fixture("slow")[0])
    a.initial = a.initial.model_copy(update={"heading_rad": 2 * np.pi - 0.001})
    model = create_dynamics_model(a.profile)
    cmds = (replace(a.current, rudder_rad=0.2),) * 2 + (replace(a.current, rudder_rad=0.03),) * 98
    ids = nt.move_indices(100, 4)
    states, moves = shooting_guess(a, model, SAT, cmds, ids)
    assert states.shape == (8, 101) and moves.shape == (2, 34)
    assert np.max(np.abs(np.diff(states[2]))) < 0.2
    assert np.all(
        np.abs(moves[:, ids] - states[6:, :-1]) <= SAT.peak_change(a.limits)[:, None] + 1e-12
    )
    assert moves[0, 0] < cmds[0].rudder_rad
    assert states[0, -1] > 300


def test_schedule_and_guards():
    assert schedule(40, 25, False) == (8, 4)
    assert schedule(10, 25, False) == schedule(40, 25, True) == (4, 2)
    with pytest.raises(ValueError):
        schedule(float("nan"), 25, False)
    with pytest.raises(ValueError, match="requires long"):
        run(300, cycles=1, adaptive_preview=True)


def test_failed_warm_retry_uses_fresh_guide_and_never_dispatches_cache(monkeypatch):
    a = SimpleNamespace(**fixture("slow")[0])
    point = nt.tp.RolloutPoint(a.now_s, a.initial, (4.5, 0.0), a.current)
    saved = PreviousPreview.after("B", (point,) * 101, (a.current,) * 100, 10)
    ctrl = SimpleNamespace(
        channel=True,
        hybrid_width_m=200,
        long_preview=True,
        adaptive_preview=True,
        previous_preview=saved,
        lateral_started=True,
        response=SAT,
    )

    def reject(*args):
        raise ValueError("short rejected")

    ctrl.propose = reject
    obs = SimpleNamespace(
        target_id="B",
        encounter=ht.EncounterType.OVERTAKING,
        own_responsibility=ht.Responsibility.GIVE_WAY,
    )
    guide = SimpleNamespace(intent=SimpleNamespace(candidate_id="test"), rollout=(point,))
    plan = SimpleNamespace(
        encounters=SimpleNamespace(assessments=[obs]),
        candidates=[guide],
        preferred_candidate_id="test",
        ranked_candidate_ids=["test"],
    )
    calls = []

    def failed(*args, **kwargs):
        calls.append(kwargs)
        raise RuntimeError("failed solve")

    monkeypatch.setattr(ht, "channel_preview", failed)
    monkeypatch.setattr(ht, "verify", lambda *args: [40.0])
    with pytest.raises(ValueError, match="no verified lateral"):
        ht.select(ctrl, a, plan, (), {"rejected": []})
    assert [c["tail_block"] for c in calls] == [4, 2]
    assert calls[0]["warm_commands"] == saved.shifted and calls[1]["warm_commands"] is None
    assert all(c["floor"] == 40.0 for c in calls) and ctrl.previous_preview is None


def test_crossing_pair_both_replays_meet_same_reserve():
    from scripts.run_p663_adaptive import pair

    result = pair("cross", 340)
    fresh, shifted = result["fresh"], result["shifted"]
    assert fresh["reserve_m"] == shifted["reserve_m"]
    for row in (fresh, shifted):
        assert row["min_gap_m"] >= row["reserve_m"] > 0
        assert row["bank_m"] >= 0 and row["moves"] == 34
