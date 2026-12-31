"""Check the interpolant bound, numeric veto and opt-in traffic solve."""

from types import SimpleNamespace

import numpy as np
import pytest

ca = pytest.importorskip("casadi")
from scripts.run_p663_adaptive import fixture, nt, prepare  # noqa: E402


def test_intermediate_speed_exceeds_endpoints_and_chord():
    a = fixture("slow")[0]["initial"]

    def point(x):
        return SimpleNamespace(
            state=a.model_copy(
                update=dict(x_m=x, y_m=0.0, heading_rad=0.0, surge_mps=2.0, sway_mps=0.0)
            )
        )

    points = [point(0), point(3)]
    # Hermite midpoint speed 3.5 exceeds the chord's 3.0. The hull bound is 5.
    for budget in [3.1, 5.0, 6.1, np.nan]:
        with pytest.raises(ValueError, match="replay veto"):
            nt._audit_speeds(points, [budget], 0.1, 6)
    nt._audit_speeds(points, [5.1], 0.1, 6)


def test_curve_bound_and_rotated_ground_speed():
    rng = np.random.default_rng(665)
    for _ in range(30):
        a, b, chord = rng.normal(size=(3, 2))
        budget = max(np.linalg.norm(v) for v in nt._velocity_controls(a, b, chord))
        for t in np.linspace(0, 1, 41):
            v = (3 * t * t - 4 * t + 1) * a + (3 * t * t - 2 * t) * b + (6 * t - 6 * t * t) * chord
            assert np.linalg.norm(v) <= budget + 1e-12
    np.testing.assert_allclose(
        np.array(nt._ground_vector(ca.DM([0, 0, np.pi / 2, 2, 1]))).ravel(), [-1, 2], atol=1e-12
    )


def test_symbolic_domain_agrees_with_policy():
    a = SimpleNamespace(**fixture("slow")[0])
    v = ca.SX.sym("v")
    shape = nt._speed_shape(a.domain, a.condition_id, v)
    f = ca.Function("shape", [v], [shape.fore_m, shape.radius_m, ca.jacobian(shape.fore_m, v)])
    for speed in np.linspace(0, a.limits.ground_speed_max_mps, 13):
        ref = a.domain.extents(speed, condition_id=a.condition_id)
        fore, radius, deriv = map(float, f(speed))
        assert fore == pytest.approx(ref.fore_m)
        assert ref.radius_m - 1e-10 <= radius <= ref.radius_m + 0.000051
        assert deriv == pytest.approx(
            a.domain.policy.response_time_s
            + speed / a.domain.manoeuvre.scenario_braking_deceleration_mps2
        )


def test_slow_reserve_veto_and_invalid_padding(monkeypatch):
    args = prepare(*fixture("slow"), 200)
    for padding in (-1, float("nan"), 6):
        with pytest.raises(ValueError, match="segment speed configuration"):
            nt.channel_preview(*args, speed_padding_mps=padding)
    a, guide, paths, assessment, response, channel = args
    reserve = min(nt.verify(a, guide, assessment, paths))
    solved = nt._solve(
        a,
        guide,
        paths,
        assessment,
        response,
        reserve,
        channel=channel,
        tail_block=8,
        speed_padding_mps=0.1,
    )
    gap = min(nt.verify(a, solved[0], assessment, paths))
    assert min(channel.margin(p.state) for p in solved[0]) > 0
    assert gap < reserve
    monkeypatch.setattr(nt, "_solve", lambda *a, **kw: solved)
    with pytest.raises(ValueError, match="channel or reserve veto"):
        nt.channel_preview(*args, speed_padding_mps=0.1)


def test_verified_head_on_preview():
    args = prepare(*fixture("head"), 320)
    points, commands, m = nt.channel_preview(*args, speed_padding_mps=0.1)
    assert len(points) == 101 and len(commands) == 100
    assert m["min_gap_m"] >= m["reserve_m"] >= 0 and m["bank_m"] >= 0
