import math

import pytest

shapely = pytest.importorskip("shapely")
from shapely.geometry import MultiPolygon, Point, box

from shipnav.experiments.geometry_metrics import (
    measure_trajectory_geometry,
    signed_geometry_clearance,
)


def _trajectory(coords, *, dt_s=1.0):
    return [
        {"east_m": x, "north_m": y, "time_s": index * dt_s}
        for index, (x, y) in enumerate(coords)
    ]


def test_signed_clearance_inside_boundary_and_outside():
    safe = box(0.0, 0.0, 10.0, 10.0)
    assert signed_geometry_clearance((5.0, 5.0), safe) == pytest.approx(5.0)
    assert signed_geometry_clearance((0.0, 5.0), safe) == pytest.approx(0.0)
    assert signed_geometry_clearance((-2.0, 5.0), safe) == pytest.approx(-2.0)


def test_signed_clearance_handles_multipolygon_and_holes():
    safe = MultiPolygon([box(0, 0, 4, 4), box(6, 0, 10, 4)])
    assert signed_geometry_clearance((2, 2), safe) == pytest.approx(2.0)
    assert signed_geometry_clearance((5, 2), safe) == pytest.approx(-1.0)
    with_hole = box(0, 0, 10, 10).difference(box(4, 4, 6, 6))
    assert signed_geometry_clearance((5, 5), with_hole) == pytest.approx(-1.0)


def test_segment_entirely_inside_has_zero_unsafe_metrics_and_exact_clearance():
    metrics, points = measure_trajectory_geometry(
        _trajectory([(2, 5), (8, 5)], dt_s=2.0), box(0, 0, 10, 10)
    )
    assert metrics["total_unsafe_segment_length_m"] == pytest.approx(0.0)
    assert metrics["unsafe_segment_count"] == 0
    assert metrics["unsafe_duration_s"] == pytest.approx(0.0)
    assert metrics["first_violation_time_s"] is None
    assert metrics["min_signed_buffer_clearance_m"] == pytest.approx(2.0)
    assert metrics["min_in_water_clearance_m"] == pytest.approx(2.0)
    assert points[1]["outside_segment_length_m"] == pytest.approx(0.0)


def test_segment_crossing_outer_boundary_reports_depth_length_duration_and_time():
    metrics, points = measure_trajectory_geometry(
        _trajectory([(5, 5), (15, 5)], dt_s=2.0), box(0, 0, 10, 10)
    )
    assert metrics["total_unsafe_segment_length_m"] == pytest.approx(5.0)
    assert metrics["unsafe_segment_count"] == 1
    assert metrics["unsafe_duration_s"] == pytest.approx(1.0)
    assert metrics["first_violation_time_s"] == pytest.approx(1.0)
    assert metrics["max_outside_excursion_depth_m"] == pytest.approx(5.0)
    assert metrics["min_signed_buffer_clearance_m"] == pytest.approx(-5.0)
    assert points[1]["outside_segment_length_m"] == pytest.approx(5.0)


def test_segment_endpoints_inside_but_crossing_hole_is_detected():
    safe = box(0, 0, 10, 10).difference(box(4, 4, 6, 6))
    metrics, points = measure_trajectory_geometry(
        _trajectory([(2, 5), (8, 5)], dt_s=6.0), safe
    )
    assert signed_geometry_clearance((2, 5), safe) > 0
    assert signed_geometry_clearance((8, 5), safe) > 0
    assert metrics["total_unsafe_segment_length_m"] == pytest.approx(2.0)
    assert metrics["unsafe_segment_count"] == 1
    assert metrics["unsafe_duration_s"] == pytest.approx(2.0)
    assert metrics["first_violation_time_s"] == pytest.approx(2.0)
    assert metrics["max_outside_excursion_depth_m"] == pytest.approx(1.0)
    assert metrics["min_signed_buffer_clearance_m"] == pytest.approx(-1.0)
    assert points[1]["outside_segment_length_m"] == pytest.approx(2.0)


def test_very_short_outside_segment_is_not_discarded_by_arbitrary_threshold():
    metrics, _ = measure_trajectory_geometry(
        _trajectory([(9.99999, 5), (10.00001, 5)], dt_s=0.02), box(0, 0, 10, 10)
    )
    assert metrics["total_unsafe_segment_length_m"] == pytest.approx(1e-5, abs=1e-10)
    assert metrics["unsafe_segment_count"] == 1
    assert metrics["unsafe_duration_s"] == pytest.approx(0.01, abs=1e-7)
    assert metrics["max_outside_excursion_depth_m"] == pytest.approx(1e-5, abs=1e-8)


def test_geometry_metrics_reject_non_monotonic_or_non_finite_trajectory():
    safe = box(0, 0, 10, 10)
    with pytest.raises(ValueError, match="strictly increasing"):
        measure_trajectory_geometry(
            [
                {"east_m": 1, "north_m": 1, "time_s": 1},
                {"east_m": 2, "north_m": 2, "time_s": 1},
            ],
            safe,
        )
    with pytest.raises(ValueError, match="finite"):
        measure_trajectory_geometry(
            [{"east_m": math.nan, "north_m": 1, "time_s": 0}], safe
        )


def test_sampled_curve_clearance_converges_for_smaller_time_steps():
    safe = Point(0.0, 0.0).buffer(10.0, quad_segs=512)

    def evaluate(dt_s):
        start_x, end_x = -4.83, 5.17
        count = round((end_x - start_x) / dt_s)
        xs = [start_x + (end_x - start_x) * i / count for i in range(count + 1)]
        coords = [(x, 9.0 - 0.1 * x * x) for x in xs]
        metrics, _ = measure_trajectory_geometry(
            _trajectory(coords, dt_s=dt_s), safe, max_sample_spacing_m=0.1
        )
        return float(metrics["min_signed_buffer_clearance_m"])

    clearance_05 = evaluate(0.5)
    clearance_025 = evaluate(0.25)
    clearance_01 = evaluate(0.1)
    reference = evaluate(0.01)
    assert abs(clearance_025 - reference) < abs(clearance_05 - reference)
    assert abs(clearance_01 - reference) < abs(clearance_025 - reference)
