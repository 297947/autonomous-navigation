import csv
import json

import pytest

from shipnav.experiments.robustness_summary import (
    load_robustness_campaigns,
    summarize_robustness_candidates,
    summarize_robustness_scenarios,
)


def _write_campaign(directory, rows):
    directory.mkdir(parents=True)
    fields = list(rows[0])
    with (directory / "robustness_summary.csv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _row(scenario_id, candidate_id, feasible, failure_reason="none"):
    return {
        "scenario_id": scenario_id,
        "scenario_type": "nominal",
        "candidate_id": str(candidate_id),
        "feasible": str(feasible).lower(),
        "failure_reason": failure_reason,
        "speed_mps": "3.568",
        "initial_heading_offset_deg": "0.0",
        "heading_kp": "0.8",
        "yaw_rate_kd": "1.5",
        "simulation_time_s": "900.0",
        "max_cross_track_m": "42.0",
        "unsafe_segment_length_m": "0.0" if feasible else "0.25",
        "min_buffer_margin_m": "2.0",
    }


def test_combines_campaigns_and_namespaces_repeated_scenario_ids(tmp_path):
    first = tmp_path / "first_campaign"
    second = tmp_path / "second_campaign"
    _write_campaign(
        first,
        [
            _row("nominal", 1, True),
            _row("nominal", 2, False, "cross_track_limit_exceeded"),
            _row("heading_m10", 1, True),
            _row("heading_m10", 2, True),
        ],
    )
    _write_campaign(
        second,
        [
            _row("nominal", 1, False, "trajectory_left_buffered_safe_water"),
            _row("nominal", 2, False, "trajectory_left_buffered_safe_water"),
            _row("controller_low", 1, True),
            _row("controller_low", 2, True),
        ],
    )

    rows, scenario_keys, candidate_ids = load_robustness_campaigns([first, second])
    assert candidate_ids == [1, 2]
    assert scenario_keys == [
        "first_campaign/nominal",
        "first_campaign/heading_m10",
        "second_campaign/nominal",
        "second_campaign/controller_low",
    ]
    candidates = summarize_robustness_candidates(
        rows, candidate_ids, expected_scenario_count=4
    )
    assert candidates[0]["feasible_count"] == 3
    assert candidates[0]["pass_rate"] == pytest.approx(0.75)
    assert candidates[1]["feasible_count"] == 2
    assert candidates[1]["robust_across_all_scenarios"] is False
    assert json.loads(candidates[0]["failure_scenarios_json"]) == [
        "second_campaign/nominal"
    ]
    scenarios = summarize_robustness_scenarios(
        rows, scenario_keys, candidate_count=2
    )
    assert scenarios[0]["pass_rate"] == pytest.approx(0.5)
    assert scenarios[0]["failure_reasons_json"] == (
        '{"cross_track_limit_exceeded": 1}'
    )


def test_rejects_campaigns_with_different_candidate_sets(tmp_path):
    first = tmp_path / "first"
    second = tmp_path / "second"
    _write_campaign(first, [_row("nominal", 1, True), _row("nominal", 2, True)])
    _write_campaign(second, [_row("nominal", 1, True)])
    with pytest.raises(ValueError, match="do not match expected"):
        load_robustness_campaigns([first, second])


def test_rejects_incomplete_scenario_candidate_coverage(tmp_path):
    campaign = tmp_path / "campaign"
    _write_campaign(
        campaign,
        [_row("nominal", 1, True), _row("heading", 1, True), _row("heading", 2, True)],
    )
    with pytest.raises(ValueError, match="scenario campaign/nominal"):
        load_robustness_campaigns([campaign])


def test_rejects_invalid_boolean_values(tmp_path):
    campaign = tmp_path / "campaign"
    row = _row("nominal", 1, True)
    row["feasible"] = "yes"
    _write_campaign(campaign, [row])
    with pytest.raises(ValueError, match="invalid boolean"):
        load_robustness_campaigns([campaign])


def test_loads_and_aggregates_optional_signed_geometry_metrics(tmp_path):
    campaign = tmp_path / "geometry_campaign"
    first = _row("nominal", 1, True)
    second = _row("nominal", 2, False, "trajectory_left_buffered_safe_water")
    for row, signed, depth, length, count, duration in [
        (first, 2.0, 0.0, 0.0, 0, 0.0),
        (second, -0.5, 0.5, 1.25, 2, 0.4),
    ]:
        row.update(
            {
                "time_step_s": "0.5",
                "max_duration_s": "1500",
                "min_signed_buffer_clearance_m": str(signed),
                "max_outside_excursion_depth_m": str(depth),
                "total_unsafe_segment_length_m": str(length),
                "unsafe_segment_count": str(count),
                "unsafe_duration_s": str(duration),
                "first_violation_time_s": "10.0" if depth else "",
                "min_in_water_clearance_m": "2.0",
                "geometry_sample_spacing_m": "0.25",
                "trajectory_interval_count": "10",
                "legacy_min_unsigned_boundary_distance_m": "0.5",
            }
        )
    _write_campaign(campaign, [first, second])

    rows, scenario_keys, candidate_ids = load_robustness_campaigns([campaign])
    candidates = summarize_robustness_candidates(rows, candidate_ids, 1)
    assert candidates[0]["minimum_signed_buffer_clearance_m"] == pytest.approx(2.0)
    assert candidates[1]["maximum_outside_excursion_depth_m"] == pytest.approx(0.5)
    assert candidates[1]["total_unsafe_segment_length_m_sum"] == pytest.approx(1.25)
    scenarios = summarize_robustness_scenarios(rows, scenario_keys, 2)
    assert scenarios[0]["minimum_signed_buffer_clearance_m"] == pytest.approx(-0.5)
    assert scenarios[0]["unsafe_segment_count_sum"] == 2
    assert scenarios[0]["unsafe_duration_s_sum"] == pytest.approx(0.4)


def test_accepts_legacy_campaigns_without_geometry_fields(tmp_path):
    campaign = tmp_path / "legacy"
    _write_campaign(campaign, [_row("nominal", 1, True)])
    rows, scenario_keys, candidate_ids = load_robustness_campaigns([campaign])
    assert rows[0]["geometry_metrics_available"] is False
    summary = summarize_robustness_candidates(rows, candidate_ids, 1)
    assert summary[0]["geometry_metrics_scenario_count"] == 0
    assert summary[0]["minimum_signed_buffer_clearance_m"] == ""
