import csv

import pytest

from scripts.compare_mmg_route_robustness_candidates import compare_route_candidates


def _write_rows(path, candidate_id, *, feasible=True, cross_track=30.0):
    fields = [
        "candidate_id",
        "scenario_id",
        "scenario_key",
        "feasible",
        "failure_reason",
        "speed_mps",
        "initial_heading_offset_deg",
        "heading_kp",
        "yaw_rate_kd",
        "time_step_s",
        "max_duration_s",
        "simulation_time_s",
        "max_cross_track_m",
        "min_signed_buffer_clearance_m",
        "max_outside_excursion_depth_m",
        "total_unsafe_segment_length_m",
        "unsafe_segment_count",
        "unsafe_duration_s",
        "geometry_metrics_available",
    ]
    rows = []
    for index, speed in enumerate((3.568, 4.2), start=1):
        rows.append(
            {
                "candidate_id": candidate_id,
                "scenario_id": f"scenario_{index}",
                "scenario_key": f"campaign/scenario_{index}",
                "feasible": str(feasible).lower(),
                "failure_reason": "" if feasible else "test_failure",
                "speed_mps": speed,
                "initial_heading_offset_deg": 0.0,
                "heading_kp": 0.8,
                "yaw_rate_kd": 1.5,
                "time_step_s": 0.5,
                "max_duration_s": 1200.0,
                "simulation_time_s": 800.0 + index,
                "max_cross_track_m": cross_track + index,
                "min_signed_buffer_clearance_m": 200.0 - index,
                "max_outside_excursion_depth_m": 0.0,
                "total_unsafe_segment_length_m": 0.0,
                "unsafe_segment_count": 0,
                "unsafe_duration_s": 0.0,
                "geometry_metrics_available": "true",
            }
        )
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def test_compares_only_identical_unique_run_configurations(tmp_path):
    baseline = tmp_path / "baseline.csv"
    candidate = tmp_path / "candidate.csv"
    _write_rows(baseline, 13, feasible=True, cross_track=30.0)
    _write_rows(candidate, 14, feasible=True, cross_track=25.0)

    result = compare_route_candidates(
        baseline,
        candidate,
        tmp_path / "out",
        expected_configurations=2,
    )

    assert result["unique_run_configuration_count"] == 2
    assert result["baseline"]["feasible_count"] == 2
    assert result["candidate"]["feasible_count"] == 2
    assert result["candidate"]["hard_gate_accepted"] is True
    assert result["delta_candidate_minus_baseline"]["maximum_cross_track_m"] == -5.0
    assert (tmp_path / "out/candidate13_vs_candidate14_26_config_comparison.csv").is_file()
    assert (tmp_path / "out/candidate13_vs_candidate14_comparison_report.md").is_file()


def test_rejects_mismatched_run_matrices(tmp_path):
    baseline = tmp_path / "baseline.csv"
    candidate = tmp_path / "candidate.csv"
    _write_rows(baseline, 13)
    _write_rows(candidate, 14)
    rows = list(csv.DictReader(candidate.open(newline="", encoding="utf-8")))
    rows[1]["max_duration_s"] = "1500"
    with candidate.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    with pytest.raises(ValueError, match="run matrix differs"):
        compare_route_candidates(
            baseline,
            candidate,
            tmp_path / "out",
            expected_configurations=2,
        )


def test_rejects_duplicate_configurations(tmp_path):
    baseline = tmp_path / "baseline.csv"
    candidate = tmp_path / "candidate.csv"
    _write_rows(baseline, 13)
    _write_rows(candidate, 14)
    rows = list(csv.DictReader(candidate.open(newline="", encoding="utf-8")))
    rows[1]["speed_mps"] = rows[0]["speed_mps"]
    with candidate.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    with pytest.raises(ValueError, match="duplicate run configuration"):
        compare_route_candidates(
            baseline,
            candidate,
            tmp_path / "out",
            expected_configurations=2,
        )


def test_rejects_missing_geometry_metrics(tmp_path):
    baseline = tmp_path / "baseline.csv"
    candidate = tmp_path / "candidate.csv"
    _write_rows(baseline, 13)
    _write_rows(candidate, 14)
    rows = list(csv.DictReader(candidate.open(newline="", encoding="utf-8")))
    rows[0]["geometry_metrics_available"] = "false"
    with candidate.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    with pytest.raises(ValueError, match="without signed geometry metrics"):
        compare_route_candidates(
            baseline,
            candidate,
            tmp_path / "out",
            expected_configurations=2,
        )


def test_fails_hard_gates_when_any_candidate_condition_fails(tmp_path):
    baseline = tmp_path / "baseline.csv"
    candidate = tmp_path / "candidate.csv"
    _write_rows(baseline, 13, feasible=True)
    _write_rows(candidate, 14, feasible=False)
    rows = list(csv.DictReader(candidate.open(newline="", encoding="utf-8")))
    rows[0]["min_signed_buffer_clearance_m"] = "-0.1"
    rows[0]["max_outside_excursion_depth_m"] = "0.1"
    rows[0]["total_unsafe_segment_length_m"] = "0.2"
    rows[0]["unsafe_segment_count"] = "1"
    rows[0]["unsafe_duration_s"] = "0.5"
    with candidate.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    result = compare_route_candidates(
        baseline,
        candidate,
        tmp_path / "out",
        expected_configurations=2,
    )

    assert result["candidate"]["hard_gate_accepted"] is False
    assert result["candidate"]["hard_gates"]["all_unique_run_configurations_feasible"] is False
    assert result["candidate"]["hard_gates"]["no_sampled_safe_water_excursion"] is False
