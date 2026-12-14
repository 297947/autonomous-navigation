import math

import pytest

from shipnav.global_planner.route_tracking import (
    cumulative_route_lengths,
    lookahead_target,
    point_at_route_distance,
    project_onto_polyline,
    rate_limit,
    wrap_angle_rad,
)


def test_cumulative_route_lengths_and_interpolation():
    route = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]
    cumulative = cumulative_route_lengths(route)
    assert cumulative == pytest.approx([0.0, 3.0, 7.0])
    assert point_at_route_distance(route, cumulative, 5.0) == pytest.approx(
        (3.0, 2.0)
    )
    assert point_at_route_distance(route, cumulative, 100.0) == route[-1]


def test_projection_returns_metric_cross_track_and_progress():
    route = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)]
    cumulative = cumulative_route_lengths(route)
    index, progress, closest, cross_track = project_onto_polyline(
        route, cumulative, (40.0, 12.0)
    )
    assert index == 0
    assert progress == pytest.approx(40.0)
    assert closest == pytest.approx((40.0, 0.0))
    assert cross_track == pytest.approx(12.0)


def test_projection_can_be_constrained_to_non_decreasing_route_progress():
    route = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)]
    cumulative = cumulative_route_lengths(route)
    index, progress, _closest, _cross_track = project_onto_polyline(
        route, cumulative, (90.0, 5.0), min_segment_index=1
    )
    assert index == 1
    assert progress >= cumulative[1]


def test_lookahead_target_advances_along_polyline_not_chord():
    route = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)]
    cumulative = cumulative_route_lengths(route)
    target, index, progress, cross_track = lookahead_target(
        route, cumulative, (80.0, 0.0), 40.0
    )
    assert index == 0
    assert progress == pytest.approx(80.0)
    assert target == pytest.approx((100.0, 20.0))
    assert cross_track == pytest.approx(0.0)


def test_angle_wrapping_handles_positive_and_negative_pi_boundary():
    assert wrap_angle_rad(3.0 * math.pi) == pytest.approx(-math.pi)
    assert wrap_angle_rad(-3.0 * math.pi) == pytest.approx(-math.pi)
    assert wrap_angle_rad(0.0) == 0.0


def test_rate_limit_enforces_rudder_rate_in_both_directions():
    maximum_rate = math.radians(5.0)
    step = 0.5
    assert rate_limit(0.0, 1.0, maximum_rate, step) == pytest.approx(
        maximum_rate * step
    )
    assert rate_limit(0.5, -1.0, maximum_rate, step) == pytest.approx(
        0.5 - maximum_rate * step
    )
    assert rate_limit(0.02, 0.0, maximum_rate, step) == 0.0


@pytest.mark.parametrize(
    "route",
    [
        [],
        [(0.0, 0.0)],
        [(0.0, 0.0), (0.0, 0.0)],
        [(0.0, 0.0), (math.inf, 1.0)],
    ],
)
def test_route_lengths_reject_invalid_polylines(route):
    with pytest.raises(ValueError):
        cumulative_route_lengths(route)


def test_lookahead_rejects_non_positive_distance():
    route = [(0.0, 0.0), (1.0, 0.0)]
    cumulative = cumulative_route_lengths(route)
    with pytest.raises(ValueError, match="lookahead"):
        lookahead_target(route, cumulative, (0.0, 0.0), 0.0)
