"""Offline straight-strip and early mode selection checks."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

pytest.importorskip("casadi")
from scripts.run_p653_following import fleet, run  # noqa: E402
from shipnav.simulation.hybrid_traffic import bank_margin  # noqa: E402


def test_rotated_bank_uses_hull_uncertainty_and_motion():
    a = fleet.pair(*fleet.cases()["overtaking"])[0].setup
    a = replace(a, route=replace(a.route, points_m=((20.0, 3.0), (20.0, 1000.0))))
    points = [SimpleNamespace(state=SimpleNamespace(x_m=x, y_m=50.0)) for x in (20.0, -2.0, 26.0)]
    margin = bank_margin(a, points, 100.0)
    assert margin == pytest.approx(50 - 22 - a.domain.hull.bounding_radius_m - 1 - 3)
    assert margin < 0


@pytest.mark.parametrize("width", [0, -1, float("inf"), float("nan")])
def test_invalid_width_fails_closed(width):
    with pytest.raises(ValueError, match="hybrid requires"):
        run(400, cycles=1, hybrid_width_m=width)


def test_insufficient_room_and_bank_veto():
    r = run(140, cycles=1, hybrid_width_m=200)
    assert r["status"] == "review_halt" and r["end_s"] == 0
    row = r["trace"][0]
    assert row["following"]["closure_m"] >= row["following"]["room_m"]
    assert row["rejected"] and all(v == "bank veto" for _, v in row["rejected"])


def test_switch_after_observed_speed_loss():
    r = run(400, True, cycles=5, hybrid_width_m=200)
    assert tuple(r["active"]) == ("B",)
    assert [t.get("mode") for t in r["trace"]] == ["follow"] * 4 + ["lateral"]
    t = r["trace"][-1]
    assert t["time_s"] == 40 and r["end_s"] == 50
    assert t["following"]["veto"] == "minimum shaft sustains closing"
    assert t["min_gap_m"] >= t["reserve_m"] >= t["preferred_m"] > 0
    assert t["bank_m"] >= 0


def test_retry_keeps_original_reserve(monkeypatch):
    from shipnav.local_planner.trajectory_planner import RolloutPoint
    from shipnav.simulation import hybrid_traffic as ht

    a = fleet.pair(*fleet.cases()["overtaking"])[0].setup

    initial = RolloutPoint(0.0, a.initial, (4.5, 0.0), a.current)
    guide = SimpleNamespace(
        intent=SimpleNamespace(candidate_id="turn", heading_offset_rad=0.2),
        rollout=(initial, initial),
    )
    assessment = SimpleNamespace(
        encounter=ht.EncounterType.OVERTAKING, own_responsibility=ht.Responsibility.GIVE_WAY
    )
    plan = SimpleNamespace(
        encounters=SimpleNamespace(assessments=[assessment]),
        candidates=[guide],
        preferred_candidate_id="turn",
        ranked_candidate_ids=["turn"],
    )
    seen = []

    def propose(setup, ref):
        seen.append(ref[-1].actuators.shaft_rps)
        return (ref[0], ref[-1]), ()

    ctrl = SimpleNamespace(channel=None, hybrid_width_m=200, lateral_started=True, propose=propose)

    def verify(setup, points, *args):
        if points is guide.rollout:
            return [10.0]
        return [9.0 if len(seen) < 3 else 11.0]

    monkeypatch.setattr(ht, "verify", verify)
    row = {"rejected": []}
    ht.select(ctrl, a, plan, (), row)
    assert seen == pytest.approx([a.current.shaft_rps * f for f in (1, 0.95, 0.85)])
    assert row["shaft_scale"] == 0.85 and row["reserve_m"] == 10.0
    assert [reason for _, reason in row["rejected"]] == ["reserve veto"] * 2


def test_hybrid_cannot_disable_strict_reserve():
    from scripts.run_p653_following import ENVELOPE, SAT, observer, run_closed_loop

    own, _ = fleet.pair(*fleet.cases()["overtaking"])
    with pytest.raises(ValueError, match="hybrid requires"):
        run_closed_loop(
            own.setup,
            own.config,
            own.tracking,
            own.encounter,
            (),
            observer(own),
            envelope=ENVELOPE,
            rolling_response=SAT,
            hybrid_width_m=200,
            require_seed_reserve=False,
        )
