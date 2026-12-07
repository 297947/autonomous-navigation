import csv
import json
from pathlib import Path

from scripts.merge_route_geometry_candidate import (
    merge_campaign_pair,
    merge_route_tables,
)


def _write_csv(path: Path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _campaign_row(scenario_id, candidate_id, *, feasible=True):
    return {
        "scenario_id": scenario_id,
        "candidate_id": str(candidate_id),
        "feasible": str(feasible).lower(),
        "speed_mps": "3.568",
        "initial_heading_offset_deg": "0",
        "heading_kp": "0.8",
        "yaw_rate_kd": "1.5",
        "simulation_time_s": "100",
        "max_cross_track_m": "30",
        "min_signed_buffer_clearance_m": "10",
        "max_outside_excursion_depth_m": "0",
        "total_unsafe_segment_length_m": "0",
        "unsafe_segment_count": "0",
        "unsafe_duration_s": "0",
    }


def test_merge_campaign_removes_one_exact_duplicate_and_adds_new_route(tmp_path):
    base = tmp_path / "base_fine"
    candidate = tmp_path / "candidate_fine"
    output = tmp_path / "merged_fine"
    base_rows = [
        _campaign_row("nominal", candidate_id)
        for candidate_id in (1, 2)
    ] + [
        _campaign_row("heading_m13", candidate_id)
        for candidate_id in (1, 2)
    ]
    candidate_rows = [_campaign_row("heading_m13", 13)]
    _write_csv(base / "robustness_summary.csv", base_rows)
    _write_csv(candidate / "robustness_summary.csv", candidate_rows)

    metadata = merge_campaign_pair(
        base,
        candidate,
        output,
        candidate_id=13,
        exclude_scenario_id="nominal",
    )
    with (output / "robustness_summary.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))

    assert len(rows) == 3
    assert {int(row["candidate_id"]) for row in rows} == {1, 2, 13}
    assert {row["scenario_id"] for row in rows} == {"heading_m13"}
    assert metadata["scenario_count"] == 1
    assert metadata["excluded_duplicate_scenario_id"] == "nominal"
    assert metadata["mmg_simulations_executed"] == 0


def test_merge_route_tables_normalizes_search_cost_and_keeps_generation_cost(tmp_path):
    base_points = tmp_path / "base_points.csv"
    new_points = tmp_path / "new_points.csv"
    base_candidates = tmp_path / "base_candidates.csv"
    new_candidates = tmp_path / "new_candidates.csv"
    output = tmp_path / "merged"

    _write_csv(base_points, [
        {"candidate_id": "1", "sequence": "0", "east_m": "0"},
        {"candidate_id": "1", "sequence": "1", "east_m": "100"},
        {"candidate_id": "2", "sequence": "0", "east_m": "0"},
        {"candidate_id": "2", "sequence": "1", "east_m": "100"},
    ])
    _write_csv(new_points, [
        {"candidate_id": "11", "sequence": "0", "east_m": "0"},
        {"candidate_id": "13", "sequence": "0", "east_m": "0"},
        {"candidate_id": "13", "sequence": "1", "east_m": "150"},
    ])
    _write_csv(base_candidates, [
        {"candidate_id": "1", "length_m": "100", "search_cost": "100"},
        {"candidate_id": "2", "length_m": "100", "search_cost": "100"},
    ])
    _write_csv(new_candidates, [
        {"candidate_id": "11", "length_m": "120", "search_cost": "140"},
        {"candidate_id": "13", "length_m": "150", "search_cost": "220", "variant": "wide_clearance"},
    ])

    manifest = merge_route_tables(
        base_points,
        new_points,
        base_candidates,
        new_candidates,
        output,
        candidate_id=13,
    )
    with (output / "route_candidates.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    candidate13 = next(row for row in rows if row["candidate_id"] == "13")
    assert candidate13["search_cost"] == "150"
    assert candidate13["generation_objective_cost"] == "220"
    assert candidate13["variant"] == "wide_clearance"
    assert manifest["candidate_count"] == 3

    with (output / "route_points.csv").open(newline="", encoding="utf-8") as stream:
        points = list(csv.DictReader(stream))
    assert {int(row["candidate_id"]) for row in points} == {1, 2, 13}



def test_merge_campaign_can_keep_fine_nominal_when_base_is_already_deduplicated(tmp_path):
    base = tmp_path / "base_fine"
    candidate = tmp_path / "candidate_fine"
    output = tmp_path / "merged_fine"
    base_rows = [
        _campaign_row("heading_m13", candidate_id)
        for candidate_id in (1, 2, 13)
    ]
    candidate_rows = [_campaign_row("heading_m13", 14)]
    _write_csv(base / "robustness_summary.csv", base_rows)
    _write_csv(candidate / "robustness_summary.csv", candidate_rows)

    metadata = merge_campaign_pair(
        base,
        candidate,
        output,
        candidate_id=14,
        exclude_scenario_id=None,
    )
    with (output / "robustness_summary.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))

    assert len(rows) == 4
    assert {int(row["candidate_id"]) for row in rows} == {1, 2, 13, 14}
    assert {row["scenario_id"] for row in rows} == {"heading_m13"}
    assert metadata["scenario_count"] == 1
    assert metadata["excluded_duplicate_scenario_id"] is None
    assert metadata["mmg_simulations_executed"] == 0
