"""Direction diagnostics must preserve the independent veto."""

import numpy as np
import pytest

pytest.importorskip("casadi")
from scripts.run_p663_adaptive import fixture, nt, prepare  # noqa: E402
from scripts.run_p666_axes import compare, retry  # noqa: E402


@pytest.fixture(scope="module")
def case():
    return prepare(*fixture("slow"), 200)


def test_exact_reconstruction_and_fail_closed(case):
    a, g, p, ass, _, _ = case
    gaps = nt.verify(a, g, ass, p)
    rows = compare(a, g, p, g, gaps, min(gaps))
    assert len(rows) == 4 and all(not row["missed"] for row in rows)
    for row, gap in zip(rows, gaps, strict=True):
        assert row["worst"]["screen_m"] == pytest.approx(gap)
        assert np.linalg.norm(row["worst"]["screen_axis"]) == pytest.approx(1)
    with pytest.raises(ValueError, match="screen mismatch"):
        compare(a, g, p, g, [0.0] * 4, min(gaps))


def test_retry_cut_keeps_original_reserve_and_is_bounded(case):
    a, g, p, ass, response, channel = case
    gaps = nt.verify(a, g, ass, p)
    calls = []

    def solve(*args, **kw):
        calls.append((args[-1], kw))
        return g, 1, ()

    rows = []
    floor = min(gaps) + 0.1
    kwargs = dict(channel=channel, speed_padding_mps=0.1, tail_block=8)
    retry(solve, rows, a, g, p, ass, response, floor, **kwargs)
    assert len(calls) == 2 and calls[0][0] == calls[1][0] == floor
    assert "extra_axes" not in calls[0][1]
    assert len(calls[1][1]["extra_axes"]) == rows[0]["cuts"] > 0
    assert not rows[0]["verified"]
    calls.clear()
    retry(solve, rows, a, g, p, ass, response, min(gaps), **kwargs)
    assert len(calls) == 1


def test_bad_directions_rejected(case):
    a, g, p, *_ = case
    own = nt.path_for(a, g)
    shape = a.domain.extents(a.limits.ground_speed_max_mps, condition_id=a.condition_id)
    for axis in [(0, 0), (np.nan, 1), (0, 1, 2)]:
        with pytest.raises(ValueError, match="unit direction"):
            nt.plane(own, p[0], 0, shape, a.screen_config, direction=axis)


def test_real_solve_preserves_reserve_or_veto():
    args = prepare(*fixture("slow"), 200)
    rows = []
    from functools import partial
    from unittest.mock import patch

    with patch.object(nt, "_solve", partial(retry, nt._solve, rows)):
        try:
            _, _, metrics = nt.channel_preview(*args, speed_padding_mps=0.1)
        except ValueError as exc:
            assert str(exc) == "channel or reserve veto" and not rows[0]["verified"]
        else:
            assert rows[0]["verified"]
            assert metrics["min_gap_m"] >= metrics["reserve_m"] == rows[0]["reserve_m"]
    assert len(rows) == 1 and rows[0]["cuts"] > 0
