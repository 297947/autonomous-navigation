import csv

import pytest

from scripts.run_speed_planning import _load_robustness_metrics


def _write_summary(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _candidate_row(candidate_id, *, geometry_count=27):
    return {
        "candidate_id": str(candidate_id),
        "scenario_count": "27",
        "feasible_count": "25",
        "pass_rate": str(25 / 27),
        "geometry_metrics_scenario_count": str(geometry_count),
        "minimum_signed_buffer_clearance_m": "-0.17436",
        "maximum_outside_excursion_depth_m": "0.17436",
        "maximum_unsafe_segment_length_m": "0.27784",
        "total_unsafe_segment_length_m_sum": "0.41207",
        "unsafe_segment_count_sum": "2",
        "unsafe_duration_s_sum": "0.14796",
        "minimum_in_water_clearance_m": "0.38578",
    }


def test_speed_planner_loads_all_270_case_geometry_diagnostics(tmp_path):
    path = tmp_path / "robustness.csv"
    _write_summary(path, [_candidate_row(1), _candidate_row(2, geometry_count=27)])

    loaded = _load_robustness_metrics(path)

    assert loaded[1]["scenario_count"] == 27
    assert loaded[1]["geometry_metrics_scenario_count"] == 27
    assert loaded[1]["pass_rate"] == pytest.approx(25 / 27)
    assert loaded[1]["minimum_signed_buffer_clearance_m"] == pytest.approx(-0.17436)
    assert loaded[1]["maximum_outside_excursion_depth_m"] == pytest.approx(0.17436)
    assert loaded[1]["total_unsafe_segment_length_m_sum"] == pytest.approx(0.41207)
    assert loaded[1]["unsafe_segment_count_sum"] == 2
    assert loaded[1]["unsafe_duration_s_sum"] == pytest.approx(0.14796)


def test_speed_planner_rejects_incomplete_geometry_coverage(tmp_path):
    path = tmp_path / "robustness.csv"
    _write_summary(path, [_candidate_row(1, geometry_count=26)])

    with pytest.raises(ValueError, match="26/27"):
        _load_robustness_metrics(path)


def test_speed_planner_rejects_duplicate_candidate_ids(tmp_path):
    path = tmp_path / "robustness.csv"
    _write_summary(path, [_candidate_row(1), _candidate_row(1)])

    with pytest.raises(ValueError, match="duplicate"):
        _load_robustness_metrics(path)
