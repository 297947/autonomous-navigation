import csv

import pytest

from scripts.run_speed_planning import _load_curvature_profiles


def _write_points(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=["candidate_id", "sequence", "curvature_inv_m"],
        )
        writer.writeheader()
        writer.writerows(rows)


def test_loads_analytic_curvature_only_for_candidates_that_supply_it(tmp_path):
    path = tmp_path / "route_points.csv"
    _write_points(
        path,
        [
            {"candidate_id": 13, "sequence": 0, "curvature_inv_m": ""},
            {"candidate_id": 13, "sequence": 1, "curvature_inv_m": ""},
            {"candidate_id": 14, "sequence": 0, "curvature_inv_m": "0"},
            {"candidate_id": 14, "sequence": 1, "curvature_inv_m": "0.004"},
            {"candidate_id": 14, "sequence": 2, "curvature_inv_m": "-0.004"},
        ],
    )

    profiles = _load_curvature_profiles(path)

    assert 13 not in profiles
    assert profiles[14] == pytest.approx((0.0, 0.004, -0.004))


def test_rejects_partial_analytic_curvature_profile(tmp_path):
    path = tmp_path / "route_points.csv"
    _write_points(
        path,
        [
            {"candidate_id": 14, "sequence": 0, "curvature_inv_m": "0"},
            {"candidate_id": 14, "sequence": 1, "curvature_inv_m": ""},
        ],
    )

    with pytest.raises(ValueError, match="partial curvature profile"):
        _load_curvature_profiles(path)


def test_rejects_non_finite_analytic_curvature_profile(tmp_path):
    path = tmp_path / "route_points.csv"
    _write_points(
        path,
        [
            {"candidate_id": 14, "sequence": 0, "curvature_inv_m": "0"},
            {"candidate_id": 14, "sequence": 1, "curvature_inv_m": "nan"},
        ],
    )

    with pytest.raises(ValueError, match="non-finite"):
        _load_curvature_profiles(path)


def test_densifies_long_route_legs_and_interpolates_analytic_curvature():
    from scripts.run_speed_planning import _densify_route_with_curvature

    points, curvature = _densify_route_with_curvature(
        [(0.0, 0.0), (120.0, 0.0)],
        (0.0, 0.003),
        max_segment_length_m=50.0,
    )

    assert points == [(0.0, 0.0), (40.0, 0.0), (80.0, 0.0), (120.0, 0.0)]
    assert curvature == pytest.approx((0.0, 0.001, 0.002, 0.003))
    assert max(
        ((second[0] - first[0]) ** 2 + (second[1] - first[1]) ** 2) ** 0.5
        for first, second in zip(points, points[1:])
    ) <= 50.0


def test_densifies_long_straight_without_inventing_curvature():
    from scripts.run_speed_planning import _densify_route_with_curvature

    points, curvature = _densify_route_with_curvature(
        [(0.0, 0.0), (1755.0, 0.0)],
        None,
        max_segment_length_m=50.0,
    )

    assert len(points) == 37
    assert curvature is None
    assert points[-1] == (1755.0, 0.0)


def test_densification_rejects_invalid_maximum_segment_length():
    from scripts.run_speed_planning import _densify_route_with_curvature

    with pytest.raises(ValueError, match="finite and positive"):
        _densify_route_with_curvature(
            [(0.0, 0.0), (100.0, 0.0)],
            None,
            max_segment_length_m=0.0,
        )
