"""P7: evidence, interruption, current-state replanning and closed-loop replay."""

import json
from dataclasses import replace
from itertools import product

import pytest

from scripts import run_p7_recovery as exp
from shipnav.simulation import closed_loop_colav as loop
from shipnav.simulation import recovery as rec


@pytest.mark.parametrize("flags", list(product([False, True], repeat=4)))
def test_all_decisions(flags):
    decision = rec.Decision(*flags)
    assert decision.allowed is all(flags)
    assert len(decision.failed) == flags.count(False)


@pytest.mark.parametrize("value", [None, 1, "yes", float("nan")])
def test_unknown_is_not_a_pass(value):
    assert not rec.Decision(True, True, value, True).allowed


@pytest.fixture(scope="module")
def setup():
    return exp.bench.setup_for(exp.ROOT, horizon=20)


def run_short(a, policy):
    return loop.run_recovery(
        a,
        exp.bench.config_for(5, 3),
        exp.bench.tracking_for(a),
        exp.bench.ENCOUNTER_CONFIG,
        (),
        exp.bench.sensor_for(),
        recovery=policy,
    )


@pytest.mark.parametrize(
    "params",
    [
        dict(observed_s=-1),
        dict(revision=(1, 0)),
        dict(minimum_depth_m=3.9),
        dict(remaining_kwh=float("nan")),
        dict(water=None),
        dict(deadline_s=2),
        dict(planning_speed_mps=3, speed_cap_mps=4),
        dict(remaining_kwh=1),
        dict(source=""),
    ],
)
def test_invalid_evidence_or_constraint_never_commits(setup, params):
    policy = rec.RecoveryPolicy(lambda t: replace(exp.frame(setup, t), **params), lambda: (1, 1))
    r = run_short(setup, policy)
    assert len(r.executed) == 1 and r.status == loop.SimulationStatus.REVIEW_HALT
    assert r.recovery_events[-1].action in ("review", "task_review")


def test_change_after_validation_discards_prefix(setup):
    revisions = iter([(1, 1), (1, 1), (1, 2)])
    r = run_short(setup, rec.RecoveryPolicy(lambda t: exp.frame(setup, t), lambda: next(revisions)))
    assert len(r.executed) == 1 and r.reason == "stale_plan"


def test_cooldown_never_continues_an_invalid_plan(setup):
    revision = (1, 1)

    def observe(t):
        nonlocal revision
        revision = (1 + int(t / 5), 1)
        return replace(exp.frame(setup, t), revision=revision)

    r = run_short(setup, rec.RecoveryPolicy(observe, lambda: revision, cooldown_s=10))
    assert r.reason == "replan_cooldown" and r.executed[-1].time_s == 10
    assert r.recovery_events[-1].action == "task_review"


@pytest.mark.parametrize("case", exp.CASES)
def test_replay(case):
    archive = json.loads((exp.ROOT / "results/p7_recovery.json").read_text())
    r = exp.simulate(case)
    assert r.reason == archive[case]["reason"]
    assert r.executed[-1].time_s == archive[case]["end_s"]
    events = r.recovery_events
    if case == "head_on":
        assert r.status == loop.SimulationStatus.ROUTE_REJOINED
        assert r.minimum_truth_hull_gap_bound_m > 0
        assert r.cycles[1].clearance[0].accepted
        assert len(events) == len(r.cycles) - 1
        assert all(e.decision.allowed for e in events)
        assert all(
            c.cross_track_m <= 15 and c.course_error_rad <= exp.pi * 8 / 180 for c in r.cycles[-2:]
        )
    elif case == "detour":
        assert events[0].action == "global_replan"
        state = r.executed[5].state
        assert events[0].route == ((state.x_m, state.y_m), (1500, 0))
        assert events[0].revision == (1, 2)
        assert r.cycles[1].tracks and r.cycles[1].committed_steps == 5
    else:
        assert r.status == loop.SimulationStatus.REVIEW_HALT
        assert (
            r.executed[-1].time_s
            == dict(renewed_risk=105, budget=90, missing=90, blocked=5, stale=5)[case]
        )
        if case == "renewed_risk":
            assert events[-1].action == "interrupt" and r.phase == loop.Phase.SUSPENDED
            assert r.cycles[-1].committed_steps == 0
        if case == "budget":
            assert events[-1].decision.failed == ("task_valid",)
        if case == "blocked":
            assert events[-1].action == "task_review"


def test_protected_servo_still_commits_only_one_step():
    pytest.importorskip("casadi")
    from scripts import run_p68_comparison as b

    a, other = b.setup_pair()
    target, sensor = b.world(b.CASES[-1], a, other)
    r = loop.run_recovery(
        a.setup,
        replace(a.config, max_cycles=1, execution_steps=1),
        a.tracking,
        a.encounter,
        (target,),
        sensor,
        envelope=b.ENVELOPE,
        rolling_response=b.SAT,
        hybrid_width_m=200,
        channel_nmpc=True,
        protection=b.POLICY,
        recovery=rec.RecoveryPolicy(lambda t: exp.frame(a.setup, t), lambda: (1, 1)),
    )
    assert len(r.executed) == 2 and r.cycles[0].committed_steps == 1
    assert not r.recovery_events and r.pending_clearance_ids


def test_servo_recovery_rechecks_each_second():
    pytest.importorskip("casadi")
    r = exp.servo(4)
    assert r.executed[-1].time_s == 93
    assert [e.time_s for e in r.recovery_events] == [90, 91, 92]
    assert all(e.decision.allowed for e in r.recovery_events)
    assert all(c.committed_steps == 1 for c in r.cycles[1:])
    assert r.phase == loop.Phase.RECOVERING


def test_failed_backup_cannot_commit(monkeypatch):
    pytest.importorskip("casadi")
    from shipnav.simulation import fallback, rolling_traffic

    def fail(*args, **kwargs):
        raise ValueError("synthetic preview failure")

    monkeypatch.setattr(rolling_traffic.RollingTraffic, "propose", fail)
    monkeypatch.setattr(fallback, "replay_guide", fail)
    r = exp.servo(2)
    assert r.status == loop.SimulationStatus.REVIEW_HALT
    assert r.reason == "no verified recovery backup"
    assert r.cycles[-1].committed_steps == 0
    assert r.executed[-1].time_s == 90
    assert any(rejection[0].startswith("p5_") for rejection in r.servo_diagnostics[-1]["rejected"])


def test_archived_servo_rejections_are_not_rejoins():
    base = json.loads((exp.ROOT / "results/p7_servo_primary.json").read_text())
    guarded = json.loads((exp.ROOT / "results/p7_servo.json").read_text())
    assert guarded["cycles"] == base["cycles"]
    for report in (base, guarded):
        assert report["status"] == "review_halt"
        assert report["end_s"] == 120
        assert report["cycles"][-1]["steps"] == 0
        assert report["events"][-1]["action"] == "interrupt"
    log = guarded["servo_log"][-1]
    assert len(log["rejected"]) == 14
    assert all("reserve" in reason for _, reason in log["rejected"])
