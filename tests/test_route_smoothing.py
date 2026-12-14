import math

import pytest

pytest.importorskip("shapely")
from shapely.geometry import LineString, box

from shipnav.global_planner.route_smoothing import (
    smooth_route_with_clothoids,
    validate_smoothed_route_in_safe_water,
)


def test_clothoid_smoothing_preserves_endpoints_and_has_continuous_curvature():
    route = [(0.0, 0.0), (300.0, 0.0), (300.0, 300.0)]
    smoothed = smooth_route_with_clothoids(
        route,
        max_curvature_inv_m=0.005,
        transition_length_m=50.0,
        sample_spacing_m=1.0,
    )

    assert smoothed.coordinates[0] == route[0]
    assert smoothed.coordinates[-1] == route[-1]
    assert len(smoothed.coordinates) > 3
    assert smoothed.turn_angles_rad == pytest.approx((math.pi / 2.0,))
    assert smoothed.curvature_inv_m[0] == pytest.approx(0.0)
    assert smoothed.curvature_inv_m[-1] == pytest.approx(0.0)
    assert max(abs(value) for value in smoothed.curvature_inv_m) == pytest.approx(
        0.005
    )
    assert smoothed.max_abs_curvature_rate_inv_m2 == pytest.approx(0.0001)
    assert smoothed.design_length_m < 600.0
    assert all(
        second > first
        for first, second in zip(
            smoothed.arc_lengths_m, smoothed.arc_lengths_m[1:]
        )
    )


def test_collinear_route_is_preserved_without_inventing_curvature():
    route = [(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)]
    smoothed = smooth_route_with_clothoids(
        route,
        max_curvature_inv_m=0.004,
        transition_length_m=100.0,
    )

    assert smoothed.coordinates == ((0.0, 0.0), (100.0, 0.0))
    assert smoothed.design_length_m == pytest.approx(100.0)
    assert smoothed.turn_angles_rad == ()
    assert smoothed.max_abs_curvature_inv_m == 0.0
    assert smoothed.max_abs_curvature_rate_inv_m2 == 0.0
    assert set(smoothed.curvature_inv_m) == {0.0}


def test_smoothing_requires_enough_straight_length_for_adjacent_fillets():
    route = [
        (0.0, 0.0),
        (100.0, 0.0),
        (100.0, 100.0),
        (200.0, 100.0),
    ]
    with pytest.raises(ValueError, match="fillets overlap"):
        smooth_route_with_clothoids(
            route,
            max_curvature_inv_m=0.01,
            transition_length_m=20.0,
            sample_spacing_m=1.0,
        )


def test_smoothing_rejects_transition_that_cannot_fit_the_turn_angle():
    with pytest.raises(ValueError, match="transition_length_m is too long"):
        smooth_route_with_clothoids(
            [(0.0, 0.0), (300.0, 0.0), (300.0, 300.0)],
            max_curvature_inv_m=0.01,
            transition_length_m=200.0,
        )


@pytest.mark.parametrize(
    "route",
    [
        [(0.0, 0.0)],
        [(0.0, 0.0), (0.0, 0.0)],
        [(0.0, 0.0), (math.inf, 0.0)],
        [(0.0, 0.0), (100.0, 0.0), (1.0, 0.0)],
    ],
)
def test_smoothing_rejects_invalid_or_reversing_routes(route):
    with pytest.raises(ValueError):
        smooth_route_with_clothoids(
            route,
            max_curvature_inv_m=0.004,
            transition_length_m=50.0,
        )


def test_safe_water_validation_checks_a_conservative_curve_envelope():
    route = smooth_route_with_clothoids(
        [(0.0, 0.0), (300.0, 0.0), (300.0, 300.0)],
        max_curvature_inv_m=0.005,
        transition_length_m=50.0,
        sample_spacing_m=2.0,
    )
    safe_water = box(-10.0, -10.0, 310.0, 310.0)

    metrics = validate_smoothed_route_in_safe_water(route, safe_water)

    assert metrics["safe_water_covered"] is True
    assert metrics["chord_approximation_error_bound_m"] == pytest.approx(
        0.0025
    )
    assert metrics["conservative_minimum_boundary_clearance_m"] > 0.0


def test_safe_water_validation_rejects_a_route_on_the_polygon_boundary():
    route = smooth_route_with_clothoids(
        [(0.0, 0.0), (300.0, 0.0)],
        max_curvature_inv_m=0.004,
        transition_length_m=100.0,
    )
    safe_water = box(0.0, -10.0, 300.0, 10.0)

    with pytest.raises(ValueError, match="conservative discretization envelope"):
        validate_smoothed_route_in_safe_water(route, safe_water)


def test_two_corner_route_with_collinear_grid_nodes_is_smoothed_without_overlap():
    route = [(50.0 * index, 50.0 * index) for index in range(8)]
    route.extend((350.0, 350.0 + 50.0 * index) for index in range(1, 12))
    route.extend(
        (350.0 + 50.0 * index, 900.0 + 50.0 * index)
        for index in range(1, 6)
    )
    source_line = LineString(route)
    smoothed = smooth_route_with_clothoids(
        route,
        max_curvature_inv_m=0.004,
        transition_length_m=100.0,
        sample_spacing_m=2.0,
    )
    safe_water = box(-100.0, -100.0, 1000.0, 1500.0)
    validation = validate_smoothed_route_in_safe_water(smoothed, safe_water)

    assert len(smoothed.turn_angles_rad) == 2
    assert smoothed.turn_angles_rad == pytest.approx(
        (math.pi / 4.0, -math.pi / 4.0)
    )
    assert smoothed.design_length_m < source_line.length
    assert smoothed.max_abs_curvature_inv_m == pytest.approx(0.004)
    assert smoothed.setbacks_m[0] == pytest.approx(154.176, abs=0.01)
    assert validation["safe_water_covered"] is True
