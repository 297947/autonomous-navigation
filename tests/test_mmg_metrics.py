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


def test_turning_metrics_interpolate_advance_transfer_and_tactical_diameter():
    rows = [
        {
            "time_s": 0.0, "x_m": 0.0, "y_m": 0.0,
            "heading_rad": 0.0, "heading_unwrapped_rad": 0.0,
            "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0,
        },
        {
            "time_s": 1.0, "x_m": 10.0, "y_m": 5.0,
            "heading_rad": math.pi / 2, "heading_unwrapped_rad": math.pi / 2,
            "surge_mps": 4.0, "sway_mps": 0.2, "yaw_rate_radps": 0.01,
        },
        {
            "time_s": 2.0, "x_m": 15.0, "y_m": 10.0,
            "heading_rad": math.pi, "heading_unwrapped_rad": math.pi,
            "surge_mps": 3.0, "sway_mps": 0.1, "yaw_rate_radps": 0.01,
        },
    ]
    metrics = maneuver_metrics(rows, "turning")
    assert metrics["advance_90_m"] == pytest.approx(10.0)
    assert metrics["transfer_90_m"] == pytest.approx(5.0)
    assert metrics["tactical_diameter_180_m"] == pytest.approx(10.0)
    assert metrics["time_to_90_deg_s"] == pytest.approx(1.0)
    assert metrics["turn_direction_consistent"] is True


def test_zigzag_metrics_calculate_overshoot_for_both_turn_directions():
    headings = [0.0, 12.0, 15.0, -12.0, -15.0, 12.0]
    rows = []
    for index, heading_deg in enumerate(headings):
        rows.append({
            "time_s": float(index), "x_m": float(index), "y_m": 0.0,
            "heading_rad": math.radians(heading_deg),
            "heading_unwrapped_rad": math.radians(heading_deg),
            "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.01,
        })
    switches = [
        {"step_index": 1, "target_heading_change_rad": math.radians(10.0), "new_direction": -1},
        {"step_index": 3, "target_heading_change_rad": math.radians(-10.0), "new_direction": 1},
    ]
    metrics = maneuver_metrics(rows, "zigzag", zigzag_switches=switches)
    assert metrics["zigzag_switch_count"] == 2
    assert metrics["overshoot_angles"][0]["overshoot_deg"] == pytest.approx(5.0)
    assert metrics["overshoot_angles"][1]["overshoot_deg"] == pytest.approx(5.0)
    assert metrics["max_overshoot_deg"] == pytest.approx(5.0)



def test_turning_metrics_project_advance_and_transfer_on_initial_heading_axis():
    heading0 = math.pi / 2.0
    rows = [
        {
            "time_s": 0.0, "x_m": 0.0, "y_m": 0.0,
            "heading_rad": heading0, "heading_unwrapped_rad": heading0,
            "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0,
        },
        {
            "time_s": 1.0, "x_m": -5.0, "y_m": 10.0,
            "heading_rad": heading0 + math.pi / 2.0,
            "heading_unwrapped_rad": heading0 + math.pi / 2.0,
            "surge_mps": 4.0, "sway_mps": 0.2, "yaw_rate_radps": 0.01,
        },
        {
            "time_s": 2.0, "x_m": -10.0, "y_m": 15.0,
            "heading_rad": heading0 + math.pi,
            "heading_unwrapped_rad": heading0 + math.pi,
            "surge_mps": 3.0, "sway_mps": 0.1, "yaw_rate_radps": 0.01,
        },
    ]
    metrics = maneuver_metrics(rows, "turning")
    assert metrics["advance_90_m"] == pytest.approx(10.0)
    assert metrics["transfer_90_m"] == pytest.approx(5.0)
    assert metrics["tactical_diameter_180_m"] == pytest.approx(10.0)



def test_interpolated_trace_comparison_handles_different_sample_rates():
    from shipnav.experiments.mmg_metrics import compare_traces_interpolated

    reference = [
        {"time_s": 0.0, "x_m": 0.0, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
         "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0},
        {"time_s": 1.0, "x_m": 5.0, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
         "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0},
        {"time_s": 2.0, "x_m": 10.0, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
         "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0},
    ]
    candidate = [
        {"time_s": 0.0, "x_m": 0.0, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
         "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0},
        {"time_s": 0.5, "x_m": 2.5, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
         "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0},
        {"time_s": 1.0, "x_m": 5.0, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
         "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0},
        {"time_s": 1.5, "x_m": 7.5, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
         "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0},
        {"time_s": 2.0, "x_m": 10.0, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
         "surge_mps": 5.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0},
    ]
    result = compare_traces_interpolated(reference, candidate)
    assert result["sample_count"] == 3
    assert result["position_rmse_m"] == pytest.approx(0.0)
    assert result["heading_rmse_deg"] == pytest.approx(0.0)


def test_interpolated_trace_comparison_uses_only_common_time_interval():
    from shipnav.experiments.mmg_metrics import compare_traces_interpolated

    def row(t):
        return {
            "time_s": t, "x_m": t, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
            "surge_mps": 1.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0,
        }

    result = compare_traces_interpolated(
        [row(0.0), row(0.25), row(0.5), row(0.75), row(1.0)],
        [row(0.25), row(0.5), row(0.75)],
    )
    assert result["sample_count"] == 3
    assert result["overlap_start_s"] == pytest.approx(0.25)
    assert result["overlap_end_s"] == pytest.approx(0.75)


def test_interpolated_trace_comparison_rejects_non_monotonic_time():
    from shipnav.experiments.mmg_metrics import compare_traces_interpolated

    rows = [
        {"time_s": 0.0, "x_m": 0.0, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
         "surge_mps": 1.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0},
        {"time_s": 0.0, "x_m": 1.0, "y_m": 0.0, "heading_unwrapped_rad": 0.0,
         "surge_mps": 1.0, "sway_mps": 0.0, "yaw_rate_radps": 0.0},
    ]
    with pytest.raises(ValueError, match="strictly increasing"):
        compare_traces_interpolated(rows, rows)
