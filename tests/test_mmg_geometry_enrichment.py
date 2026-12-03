import csv
import json
from pathlib import Path

import pytest

shapely = pytest.importorskip("shapely")
from shapely.geometry import box

from scripts.enrich_mmg_route_geometry import enrich_campaign


def _write_csv(path: Path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def test_enrich_campaign_reuses_archived_trajectory_without_mmg_execution(tmp_path):
    source = tmp_path / "raw_campaign"
    scenario = source / "nominal"
    summary_row = {
        "scenario_id": "nominal",
        "scenario_type": "nominal",
        "speed_mps": "3.568",
        "initial_heading_offset_deg": "0.0",
        "heading_kp": "0.8",
        "yaw_rate_kd": "1.5",
        "candidate_id": "1",
        "feasible": "false",
        "failure_reason": "trajectory_left_buffered_safe_water",
        "reached_goal": "false",
        "simulation_time_s": "2.0",
        "route_length_m": "100.0",
        "actual_track_length_m": "10.0",
        "route_progress_m": "10.0",
        "unsafe_segment_length_m": "1.0",
        "max_cross_track_m": "1.0",
        "max_rudder_deg": "1.0",
        "max_rudder_rate_deg_s": "1.0",
        "max_yaw_rate_radps": "0.01",
        "min_speed_mps": "3.0",
        "max_speed_mps": "3.5",
        "min_buffer_margin_m": "1.0",
        "trajectory_points": "2",
        "final_east_m": "11.0",
        "final_north_m": "5.0",
    }
    _write_csv(source / "robustness_summary.csv", [summary_row])
    _write_csv(scenario / "route_feasibility.csv", [{"candidate_id": "1", "feasible": "false"}])
    _write_csv(
        scenario / "mmg_trajectory_points.csv",
        [
            {"candidate_id": "1", "sequence": "0", "time_s": "0.0", "east_m": "9.0", "north_m": "5.0", "buffer_margin_m": "1.0", "outside_segment_length_m": "0.0"},
            {"candidate_id": "1", "sequence": "1", "time_s": "2.0", "east_m": "11.0", "north_m": "5.0", "buffer_margin_m": "1.0", "outside_segment_length_m": "1.0"},
        ],
    )
    (scenario / "metadata.json").write_text(
        json.dumps({"time_step_s": 2.0, "max_duration_s": 100.0}),
        encoding="utf-8",
    )
    raw_summary_before = (source / "robustness_summary.csv").read_bytes()

    output = tmp_path / "derived_campaign"
    metadata = enrich_campaign(source, output, box(0.0, 0.0, 10.0, 10.0))

    assert metadata["mmg_simulations_executed"] == 0
    assert metadata["trajectory_point_count"] == 2
    assert (source / "robustness_summary.csv").read_bytes() == raw_summary_before
    with (output / "robustness_summary.csv").open(newline="", encoding="utf-8") as stream:
        enriched = next(csv.DictReader(stream))
    assert float(enriched["min_signed_buffer_clearance_m"]) == pytest.approx(-1.0)
    assert float(enriched["max_outside_excursion_depth_m"]) == pytest.approx(1.0)
    assert float(enriched["total_unsafe_segment_length_m"]) == pytest.approx(1.0)
    assert float(enriched["unsafe_duration_s"]) == pytest.approx(1.0)
    assert float(enriched["first_violation_time_s"]) == pytest.approx(1.0)
    assert float(enriched["legacy_min_unsigned_boundary_distance_m"]) == pytest.approx(1.0)
