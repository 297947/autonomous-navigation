"""No accepted preview without robust P5 evidence and independent replay."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

pytest.importorskip("casadi")
from scripts.run_p65_traffic import (  # noqa: E402
    ENCOUNTER_CONFIG,
    ENVELOPE,
    RESPONSE,
    EncounterAssessor,
    fixture,
)
from shipnav.local_planner import nmpc_traffic as module  # noqa: E402
from shipnav.local_planner.noncooperative import alternatives  # noqa: E402


@pytest.mark.parametrize("case", ["missing", "intrusion", "incomplete"])
def test_no_optimization_without_evidence(case, monkeypatch):
    a, c = fixture("head" if case == "incomplete" else case)
    if case == "incomplete":
        a["traffic_snapshot_complete"] = False
    monkeypatch.setattr(module, "optimize", lambda *args: pytest.fail("unexpected solve"))
    result = module.refine(a, c, EncounterAssessor(ENCOUNTER_CONFIG), ENVELOPE, RESPONSE)
    assert result["status"] == "review"


@pytest.fixture(scope="module")
def head():
    a, c = fixture("head")
    plan = module.tp.plan_local_trajectories(
        **a, contacts=(c,), assessor=EncounterAssessor(ENCOUNTER_CONFIG)
    )
    guide = next(
        v.rollout for v in plan.candidates if v.intent.candidate_id == plan.preferred_candidate_id
    )
    return (
        SimpleNamespace(**a),
        guide,
        plan.encounters.assessments[0],
        (c.path, *alternatives(c.path, ENVELOPE)),
    )


def test_veto_on_missing_branch_or_traffic(head):
    a, g, assessment, paths = head
    with pytest.raises(ValueError, match="missing"):
        module.verify(a, g, assessment, paths[:-1])
    last = paths[-1]
    collision = replace(
        last,
        states=tuple(
            replace(s, position_m=(p.state.x_m, p.state.y_m))
            for s, p in zip(last.states, g, strict=True)
        ),
    )
    with pytest.raises(ValueError, match="traffic veto"):
        module.verify(a, g, assessment, (*paths[:-1], collision))


def test_optimized_preview():
    # Use the robust candidate selected by the full integration, not a CV-only seed.
    row = module.refine(*fixture("head"), EncounterAssessor(ENCOUNTER_CONFIG), ENVELOPE, RESPONSE)
    assert row["status"] == "verified_preview", row
    assert row["hold_first_possible_s"] > 12
    assert len(row["gaps_m"]) == 4
    assert min(row["gaps_m"]) >= min(row["seed_gaps_m"])
    assert row["peak_m"] < row["seed_peak_m"]
