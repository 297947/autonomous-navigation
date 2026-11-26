import math

import pytest

from shipnav.experiments.mmg_metrics import (
    compare_traces,
    maneuver_metrics,
    path_length,
    wrap_pi,
)


def make_rows():
    return [
        {
            "time_s": 0.0, "x_m": 0.0, "y_m": 0.0,
            "heading_rad": 0.0, "heading_unwrapped_rad": 0.0,
            "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0,
        },
        {
            "time_s": 1.0, "x_m": 5.0, "y_m": 0.0,
            "heading_rad": 0.0, "heading_unwrapped_rad": 0.0,
            "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0,
        },
        {
            "time_s": 2.0, "x_m": 10.0, "y_m": 0.0,
            "heading_rad": 0.0, "heading_unwrapped_rad": 0.0,
            "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0,
        },
    ]


def test_wrap_pi_handles_angle_boundary():
    assert wrap_pi(2.0 * math.pi + 0.2) == pytest.approx(0.2)
    assert wrap_pi(-2.0 * math.pi - 0.2) == pytest.approx(-0.2)


def test_path_length_for_straight_line():
    assert path_length(make_rows()) == pytest.approx(10.0)


def test_straight_metrics_report_zero_cross_track():
    metrics = maneuver_metrics(make_rows(), "straight")
    assert metrics["max_abs_cross_track_m"] == pytest.approx(0.0)
    assert metrics["path_length_m"] == pytest.approx(10.0)
    assert metrics["speed_change_mps"] == pytest.approx(0.0)


def test_compare_traces_zero_for_identical_trajectories():
    rows = make_rows()
    metrics = compare_traces(rows, rows)
    assert metrics["position_rmse_m"] == pytest.approx(0.0)
    assert metrics["heading_rmse_deg"] == pytest.approx(0.0)
    assert metrics["surge_rmse_mps"] == pytest.approx(0.0)


def test_compare_traces_rejects_mismatched_timestamps():
    reference = make_rows()
    candidate = make_rows()
    candidate[1]["time_s"] = 2.0
    with pytest.raises(ValueError, match="timestamps"):
        compare_traces(reference, candidate)
