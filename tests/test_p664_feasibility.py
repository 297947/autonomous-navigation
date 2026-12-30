"""Diagnostics cannot return executable results or alter strict solves."""

from dataclasses import replace
from inspect import signature

import numpy as np
import pytest

pytest.importorskip("casadi")
pytest.importorskip("scipy")
from scripts.run_p663_adaptive import fixture, prepare  # noqa: E402
from shipnav.local_planner import feasibility as diag  # noqa: E402


def test_endpoint_branch_order_and_reserve_decomposition():
    values = np.full((100, 4, 2), -1.0)
    values[17, 3, 1] = 4.2
    values[19, 3, 0] = 0.2
    result = diag.summarize(values, 3.0)
    branch = result["branches"]["slowdown"]
    assert branch["segment_start_s"] == 17 and branch["violated_segments"] == 2
    assert result["excess_without_reserve_or_buffer_m"] == pytest.approx(1.1)
    values[0, 0, 0] = np.nan
    with pytest.raises(ValueError):
        diag.summarize(values, 0.0)


@pytest.fixture(scope="module")
def case():
    return prepare(*fixture("slow"), 200)


def test_lp_detects_impossible_plane_at_fixed_start(case):
    a, g, p, _, _, ch = case
    lower = diag.geometric_bound(a, g, p, ch, 1000.0)
    assert lower > 500
    assert diag.geometric_bound(a, g, p, replace(ch, width_m=300), 1000.0) <= lower + 1e-6


def test_diagnostics_isolated(case):
    assert "diagnostic" not in signature(diag.nt._solve).parameters
    assert "diagnostic" not in signature(diag.nt.channel_preview).parameters
    a, g, p, assessor, response, channel = case
    with pytest.raises(ValueError, match="four branches"):
        diag.diagnose(a, g, p[:-1], assessor, response, channel, floor=0.0, tail_block=2, width=200)
    result = diag.diagnose(*case, floor=0.0, tail_block=8, width=200, compare_axes=True)
    assert result["status"] == "diagnostic_only"
    assert "commands" not in result and "points" not in result and "states" not in result
    assert set(result["guide_planes"]["branches"]) == set(diag.BRANCHES)
    assert result["worst_excess_m"] <= result["slack_m"] + 1e-5
    assert result["slack_m"] >= -1e-5
    best = result["segment_scan_replay"]["worst_excess_m"]
    for key in ("original_axes_replay", "updated_axes_replay"):
        assert best <= result[key]["worst_excess_m"] + 1e-7
    assert (
        result["sized_scan_replay"]["worst_excess_m"]
        <= result["sized_original_replay"]["worst_excess_m"] + 1e-7
    )
    assert (
        result["sized_original_replay"]["worst_excess_m"]
        <= result["original_axes_replay"]["worst_excess_m"] + 1e-7
    )
