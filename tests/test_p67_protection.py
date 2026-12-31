"""P6.7 fresh observations, independent replay and deterministic refusal."""

from types import SimpleNamespace

import pytest

pytest.importorskip("casadi")
from scripts.run_p67_protection import POLICY, run  # noqa: E402
from shipnav.simulation import fallback as fb  # noqa: E402


@pytest.mark.parametrize("value", [0, -1, float("inf"), float("nan")])
def test_require_positive_bounds(value):
    with pytest.raises(ValueError):
        fb.Protection(value, 0.4)
    with pytest.raises(ValueError):
        fb.Protection(1, value)


def test_snapshot_identity_and_time():
    ctrl = SimpleNamespace(last_observation=None, protection=POLICY)

    def check(name, t, vy=0):
        obs = SimpleNamespace(vessel_id=name, observed_at_s=t, ground_velocity_mps=(2, vy))
        return fb.observation_fault(ctrl, [SimpleNamespace(observation=obs)], True)

    assert check("B", 0) is None
    assert check("B", 0) == "observation_discontinuity"
    assert check("C", 1) == "observation_discontinuity"
    assert check("B", 1, 0.4) == "target_velocity_jump"
    assert fb.observation_fault(ctrl, [], False) == "missing_or_invalid_observation"
    assert ctrl.last_observation.observed_at_s == 0


@pytest.mark.parametrize(
    ("error", "code"),
    [
        (RuntimeError("Maximum_WallTime_Exceeded"), "timeout"),
        (RuntimeError("Maximum_Iterations_Exceeded"), "iteration_limit"),
        (RuntimeError("Infeasible_Problem_Detected"), "infeasible"),
        (RuntimeError("Invalid_Number_Detected"), "numerical_failure"),
        (ValueError("traffic veto: potential_conflict"), "traffic_veto"),
        (ValueError("numeric channel violation"), "bank_veto"),
        (ValueError("stage motion limit"), "physical_veto"),
    ],
)
def test_reason(error, code):
    assert fb.reason(error) == code


def test_no_old_command_after_timeout(monkeypatch):
    ctrl = SimpleNamespace(
        protection=POLICY,
        previous_preview=object(),
        degraded=False,
        solver=SimpleNamespace(commands=(object(),), _guess=object(), model=None),
        response=None,
        propose=lambda *args: ((), ()),
    )
    a = SimpleNamespace()
    seed = SimpleNamespace(
        intent=SimpleNamespace(candidate_id="x"), rollout=(), status=fb.tp.CandidateStatus.ELIGIBLE
    )
    plan = SimpleNamespace(
        encounters=SimpleNamespace(assessments=(object(),)),
        candidates=(seed,),
        preferred_candidate_id="x",
        ranked_candidate_ids=("x",),
    )
    clock = iter([0, 11])
    monkeypatch.setattr(fb, "monotonic", lambda: next(clock))
    monkeypatch.setattr(fb, "verify", lambda *args: [1.0] * 4)

    def veto(*args):
        raise ValueError("traffic veto")

    monkeypatch.setattr(fb, "match_screen", veto)
    monkeypatch.setattr(fb, "replay_guide", veto)
    row = {"rejected": []}
    with pytest.raises(ValueError, match="no independently verified"):
        fb.select(ctrl, a, plan, [None] * 4, row)
    assert ctrl.previous_preview is None and ctrl.solver._guess is None
    assert ctrl.solver.commands == ()
    assert row["rejected"][0]["reason"] == "timeout"


def test_fresh_step_after_fault():
    result = run("timeout")
    first, second = result["trace"]
    assert first["mode"] == "follow" and first["rejected"][0]["reason"] == "timeout"
    assert second["recovering"] and second["time_s"] == 1 and second["mode"] == "nmpc"
    assert result["active"] == ("B",)
    assert first["committed_steps"] == second["committed_steps"] == 1
    assert all(t["min_gap_m"] >= t["reserve_m"] >= t["preferred_m"] for t in result["trace"])


@pytest.mark.parametrize(
    ("fault", "expected"),
    [("missing", "missing_or_invalid_observation"), ("jump", "target_velocity_jump")],
)
def test_observation_halt(fault, expected):
    r = run(fault)
    assert r["status"] == "review_halt" and r["reason"] == expected
    assert r["end_s"] == 1 and r["trace"][-1]["committed_steps"] == 0
    assert r["active"] == ("B",)


@pytest.mark.parametrize("gaps", [[], [1] * 3, [1, 2, float("nan"), 3], [1, 1, 1, -1]])
def test_missing_or_invalid_traffic_evidence(gaps):
    with pytest.raises(ValueError):
        fb.minimum_gap(gaps)


def test_all_candidates_rejected():
    result = run("normal", 140, cycles=1)
    assert result["status"] == "review_halt" and result["end_s"] == 0
    (row,) = result["trace"]
    assert row["committed_steps"] == 0 and row["mode"] == "review"
    assert any(item["reason"] == "traffic_veto" for item in row["rejected"])
    assert result["active"] == ("B",)


def test_p5_replayed_after_both_rejections():
    result = run("p5_only", cycles=1)
    (row,) = result["trace"]
    assert row["mode"] == "p5" and row["committed_steps"] == 1
    assert [x["source"] for x in row["rejected"]] == ["nmpc", "follow"]
    assert row["min_gap_m"] >= row["reserve_m"] >= row["preferred_m"]
    assert row["bank_m"] >= 0 and result["active"] == ("B",)


@pytest.mark.parametrize(
    ("fault", "reason"),
    [
        ("physical", "physical_veto"),
        ("deadline", "timeout"),
        ("infeasible", "infeasible"),
        ("numerical", "numerical_failure"),
    ],
)
def test_fault_does_not_commit_primary(fault, reason):
    r = run(fault, cycles=1)
    (row,) = r["trace"]
    assert row["rejected"][0]["reason"] == reason
    assert row["mode"] == "follow" and row["committed_steps"] == 1
    assert row["min_gap_m"] >= row["preferred_m"] and row["bank_m"] >= 0
