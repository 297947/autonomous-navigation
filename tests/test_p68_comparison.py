"""The archived benchmark must be a full paired matrix, including vetoes."""

import json
from pathlib import Path

import pytest

pytest.importorskip("casadi")
from scripts import run_p68_comparison as bench  # noqa: E402

RESULTS = Path(__file__).resolve().parents[1] / "results"


def read(name):
    return json.loads((RESULTS / f"p68_{name}.json").read_text())


def test_archived_matrix_and_no_unearned_success():
    runs = read("runs")
    summary = read("summary")
    assert summary["task_completion_assessed"] is False
    assert len(runs) == len(bench.METHODS) * len(bench.CASES)
    assert bench.aggregate(runs) == {k: summary[k] for k in ("totals", "pairs")}
    for r in runs:
        if not r["duration_s"]:
            assert r["minimum_gap_m"] is None
        if r["case"] in ("tight", "missing", "slowdown", "turn"):
            assert r["trace"][-1]["committed_steps"] == 0
        if r["case"] in ("missing", "slowdown"):
            assert r["duration_s"] <= 1
        assert all(t["active"] == ["B"] for t in r["trace"])


def test_missing_or_mismatched_arm_rejected():
    rows = read("runs")
    with pytest.raises(ValueError):
        bench.aggregate(rows[:-1])
    rows[1]["trace"][0]["robust"] = "other"
    with pytest.raises(ValueError, match="unmatched initial"):
        bench.aggregate(rows)


def test_shortened_execution_or_reduced_reserve_rejected():
    rows = read("runs")
    r = next(r for r in rows if r["duration_s"] > 0)
    first = r["trace"][0]
    first["committed_steps"] = 2
    with pytest.raises(ValueError, match="commit grid"):
        bench.aggregate(rows)
    first["committed_steps"] = 1
    first["reserve_m"] = first["preferred_m"] - 1
    with pytest.raises(ValueError, match="unverified execution"):
        bench.aggregate(rows)


@pytest.mark.parametrize("method", bench.METHODS)
def test_real_paired_decision(method):
    case = bench.Case("smoke", 300, 1)
    r = bench.run(bench.setup_pair(), case, method)
    bench.validate(case, method, r)
    assert bool(r["solves"]) == (method in ("nmpc", "protected"))
    assert r["trace"][0]["cv"] != r["trace"][0]["robust"]
    if method == "protected":
        assert r["trace"][0]["mode"] == "follow"
        assert r["duration_s"] == 1
    else:
        assert r["status"] == "review_halt" and r["duration_s"] == 0
