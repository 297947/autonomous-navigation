"""Regression against the original continuous separating-axis test."""

import json
import math
import random
from dataclasses import asdict, replace
from pathlib import Path
from unittest.mock import patch

import pytest

from shipnav.local_planner import dynamic_domain as dd
from shipnav.schemas.vessel import HullEnvelope

HULL = HullEnvelope(length_overall_m=20, maximum_beam_m=6, reference_offset_bound_m=0)
CONFIG = dd.DomainScreenConfig(16, 1, 2, 2, 0.6, 0)
SHAPES = [dd.BodyExtents(13, 9, 5, 3)] * 16


def path(name, x, heading=0):
    states = tuple(dd.DomainState(t, (x, 0), (0, 0), heading, None, 0, 0) for t in range(17))
    return dd.VesselPath(name, 0, HULL, states)


@pytest.mark.parametrize("x", [0, 23, math.nextafter(23, math.inf), -19, 100])
def test_threshold_and_stationary_relative_chord(x):
    args = path("own", 0), path("target", x), SHAPES, CONFIG
    with patch.object(dd, "_scalar_screen_layer", side_effect=AssertionError):
        actual = dd._screen_layer(*args, expanded=True)
    assert actual == dd._scalar_screen_layer(*args, expanded=True)
    assert (actual.status == dd.ScreenStatus.POTENTIAL_CONFLICT) == (-19 <= x <= 23)


def test_rotating_asymmetric_layers():
    rng = random.Random(69)

    def trajectory(name):
        p = path(name, 0)
        angle = rng.uniform(-math.pi, math.pi)
        return replace(
            p,
            states=tuple(
                replace(
                    s,
                    position_m=(rng.uniform(-90, 90), rng.uniform(-90, 90)),
                    position_covariance_enu=((1, 0.1), (0.1, 2)),
                    heading_rad=angle + rng.uniform(-0.25, 0.25),
                    heading_error_bound_rad=0.03,
                    position_error_bound_m=1,
                )
                for s in p.states
            ),
        )

    for _ in range(24):
        shapes = [dd.BodyExtents(*(rng.uniform(2, 25) for _ in range(4))) for _ in range(16)]
        args = trajectory("a"), trajectory("b"), shapes, CONFIG
        for expanded in (True, False):
            assert dd._screen_layer(*args, expanded=expanded) == dd._scalar_screen_layer(
                *args, expanded=expanded
            )


@pytest.mark.parametrize(
    "field", ["heading_rad", "heading_error_bound_rad", "position_error_bound_m"]
)
def test_partial_evidence_keeps_conflict(field):
    p = path("b", 5)
    p = replace(p, states=(*p.states[:-1], replace(p.states[-1], **{field: None})))
    args = path("a", 0), p, SHAPES, CONFIG
    result = dd._screen_layer(*args, expanded=True)
    assert result == dd._scalar_screen_layer(*args, expanded=True)
    assert result.status == dd.ScreenStatus.POTENTIAL_CONFLICT


def test_numeric_exception_replays_layer():
    args = path("a", 0), path("b", 23), SHAPES, CONFIG
    with patch.object(dd, "_batch_gaps", side_effect=FloatingPointError):
        assert dd._screen_layer(*args, expanded=False) == dd._scalar_screen_layer(
            *args, expanded=False
        )


def test_archive_and_live_pair():
    pytest.importorskip("casadi")
    from scripts import run_p69_timing as timing

    root = Path(__file__).resolve().parents[1] / "results"
    report = json.loads((root / "p69_timing.json").read_text())
    cases = timing.bench.CASES
    assert report["cases"] == list(map(asdict, cases))
    assert report["matches_p68_protected"]
    reference = {
        r["case"]: timing.behavior(r)
        for r in json.loads((root / "p68_runs.json").read_text())
        if r["method"] == "protected"
    }
    for name in ("scalar", "batch"):
        runs = [r for r in report["runs"] if r["backend"] == name]
        assert [r["case"] for r in runs] == [c.name for c in cases]
        rows = []
        for r in runs:
            assert r["init_ms"] >= 0
            assert len(r["cycles_ms"]) == len(reference[r["case"]]["trace"])
            for row in r["cycles_ms"]:
                assert all(math.isfinite(v) and v >= 0 for v in row.values())
                assert sum(row.values()) == pytest.approx(2 * row["total"])
                rows.append(row)
        stats = report["stats"][name]["overall"]
        assert stats["over_1s"] == timing.summary(rows)["over_1s"]
        assert stats["p95_ms"] == pytest.approx(timing.summary(rows)["p95_ms"])
    pair = timing.bench.setup_pair()
    for backend in (dd._scalar_screen_layer, dd._screen_layer):
        result, sample = timing.measure(pair, cases[0], backend)
        assert result == reference[cases[0].name]
        assert sample["cycles_ms"][0]["plan"] > 0
