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
