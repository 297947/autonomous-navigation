"""Offline geometry post-processing for archived MMG route trajectories.

This script reuses saved trajectory CSVs and the original ENC safe-water WKB.
It never initializes a vessel model or reruns pymaneuvering/MMG simulations.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any

from shapely import from_wkb

from shipnav.experiments.geometry_metrics import measure_trajectory_geometry


SUMMARY_METRICS = (
    "min_signed_buffer_clearance_m",
    "max_outside_excursion_depth_m",
    "total_unsafe_segment_length_m",
    "unsafe_segment_count",
    "unsafe_duration_s",
    "first_violation_time_s",
    "min_in_water_clearance_m",
    "trajectory_interval_count",
    "geometry_sample_spacing_m",
)
POINT_METRICS = (
    "signed_buffer_clearance_m",
    "outside_segment_length_m",
    "outside_segment_duration_s",
    "outside_excursion_depth_m",
)


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def enrich_campaign(
    campaign_dir: Path,
    output_dir: Path,
    safe_water: Any,
    *,
    max_sample_spacing_m: float = 0.25,
) -> dict[str, Any]:
    """Enrich one archived campaign without modifying its source files."""
    source_summary = campaign_dir / "robustness_summary.csv"
    if not source_summary.is_file():
        raise FileNotFoundError(f"missing campaign summary: {source_summary}")
    raw_summary = _read_csv(source_summary)
    if not raw_summary:
        raise ValueError(f"empty campaign summary: {source_summary}")

    scenario_ids = sorted({str(row["scenario_id"]) for row in raw_summary})
    metrics_by_key: dict[tuple[str, int], dict[str, Any]] = {}
    scenario_metadata: dict[str, dict[str, Any]] = {}
    total_trajectory_points = 0
    enriched_trajectory_file_count = 0

    for scenario_id in scenario_ids:
        source_scenario = campaign_dir / scenario_id
        metadata_path = source_scenario / "metadata.json"
        result_path = source_scenario / "route_feasibility.csv"
        trajectory_path = source_scenario / "mmg_trajectory_points.csv"
        if not metadata_path.is_file() or not result_path.is_file():
            raise FileNotFoundError(f"incomplete archived scenario: {source_scenario}")
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        scenario_metadata[scenario_id] = metadata
        dt_s = float(metadata["time_step_s"])
        max_duration_s = float(metadata["max_duration_s"])
        if not math.isfinite(dt_s) or dt_s <= 0 or not math.isfinite(max_duration_s) or max_duration_s <= 0:
            raise ValueError(f"invalid time settings in {metadata_path}")

        grouped: dict[int, list[dict[str, Any]]] = defaultdict(list)
        trajectory_rows = _read_csv(trajectory_path) if trajectory_path.is_file() else []
        for row in trajectory_rows:
            grouped[int(row["candidate_id"])].append({
                **row,
                "candidate_id": int(row["candidate_id"]),
                "sequence": int(row["sequence"]),
                "east_m": float(row["east_m"]),
                "north_m": float(row["north_m"]),
                "time_s": float(row["time_s"]),
            })
        for candidate_rows in grouped.values():
            candidate_rows.sort(key=lambda row: row["sequence"])

        result_rows = _read_csv(result_path)
        candidate_ids = {int(row["candidate_id"]) for row in result_rows}
        if set(grouped) - candidate_ids:
            raise ValueError(f"trajectory candidate IDs mismatch in {source_scenario}")

        enriched_points: list[dict[str, Any]] = []
        for candidate_id in sorted(candidate_ids):
            track = grouped.get(candidate_id, [])
            metrics, point_metrics = measure_trajectory_geometry(
                track,
                safe_water,
                max_sample_spacing_m=max_sample_spacing_m,
            )
            metrics_by_key[(scenario_id, candidate_id)] = metrics
            for point, point_metric in zip(track, point_metrics, strict=True):
                enriched = dict(point)
                enriched.update(point_metric)
                enriched_points.append(enriched)

        total_trajectory_points += len(trajectory_rows)
        if enriched_points:
            _write_csv(
                output_dir / scenario_id / "mmg_trajectory_points_geometry.csv",
                enriched_points,
            )
            enriched_trajectory_file_count += 1

    enriched_summary: list[dict[str, Any]] = []
    for row in raw_summary:
        scenario_id = str(row["scenario_id"])
        candidate_id = int(row["candidate_id"])
        metrics = metrics_by_key[(scenario_id, candidate_id)]
        enriched = dict(row)
        enriched["legacy_min_unsigned_boundary_distance_m"] = row.get(
            "min_legacy_unsigned_boundary_distance_m", row.get("min_buffer_margin_m", "")
        )
        enriched["time_step_s"] = float(scenario_metadata[scenario_id]["time_step_s"])
        enriched["max_duration_s"] = float(scenario_metadata[scenario_id]["max_duration_s"])
        for field in SUMMARY_METRICS:
            value = metrics[field]
            enriched[field] = "" if value is None else value
        enriched_summary.append(enriched)

    _write_csv(output_dir / "robustness_summary.csv", enriched_summary)
    metadata_out = {
        "status": "completed",
        "operation": "offline_geometry_postprocessing_only",
        "mmg_simulations_executed": 0,
        "source_campaign_dir": str(campaign_dir),
        "source_robustness_summary_sha256": _sha256(source_summary),
        "safe_water_geometry_prebuffered": True,
        "additional_hull_buffer_applied": False,
        "max_sample_spacing_m": max_sample_spacing_m,
        "scenario_count": len(scenario_ids),
        "candidate_count": len({int(row["candidate_id"]) for row in raw_summary}),
        "simulation_count": len(raw_summary),
        "trajectory_file_count": enriched_trajectory_file_count,
        "trajectory_point_count": total_trajectory_points,
        "geometry_semantics": {
            "signed_clearance": "positive inside; zero on boundary; negative outside",
            "outside_segment_length": "exact line.difference(prebuffered_safe_water).length",
            "unsafe_duration": "outside chord length / chord length * observed segment duration",
            "first_violation_time": "linear interpolation to first exterior point on a sampled chord",
            "maximum_excursion_depth": "sampled along exterior chord components at no more than max_sample_spacing_m",
            "min_in_water_clearance": "minimum boundary distance at recorded in-water MMG state points",
            "observation_window": "saved trajectory only; ends at the original simulation termination",
        },
        "source_files_preserved": True,
    }
    (output_dir / "geometry_metrics_metadata.json").write_text(
        json.dumps(metadata_out, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return metadata_out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign-dirs", nargs="+", required=True, type=Path)
    parser.add_argument("--navigable-geometry-wkb", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, default=Path("results/mmg_route_geometry_metrics"))
    parser.add_argument("--max-sample-spacing-m", type=float, default=0.25)
    args = parser.parse_args()

    if not math.isfinite(args.max_sample_spacing_m) or args.max_sample_spacing_m <= 0:
        parser.error("--max-sample-spacing-m must be finite and positive")
    geometry_path = args.navigable_geometry_wkb.expanduser().resolve()
    if not geometry_path.is_file():
        parser.error(f"safe-water WKB is missing: {geometry_path}")
    safe_water = from_wkb(geometry_path.read_bytes())
    if safe_water.is_empty or not safe_water.is_valid:
        parser.error("safe-water WKB must contain a valid non-empty geometry")

    campaign_dirs = [path.expanduser().resolve() for path in args.campaign_dirs]
    campaign_names = [path.name for path in campaign_dirs]
    if len(campaign_names) != len(set(campaign_names)):
        parser.error("campaign directory names must be unique")

    output_root = args.output_dir.expanduser().resolve()
    output_root.mkdir(parents=True, exist_ok=True)
    campaigns = []
    for campaign_dir, campaign_name in zip(campaign_dirs, campaign_names, strict=True):
        result = enrich_campaign(
            campaign_dir,
            output_root / campaign_name,
            safe_water,
            max_sample_spacing_m=args.max_sample_spacing_m,
        )
        campaigns.append(result)
        print(
            f"ENRICHED campaign={campaign_name} simulations={result['simulation_count']} "
            f"trajectory_points={result['trajectory_point_count']} mmg_simulations=0",
            flush=True,
        )

    manifest = {
        "status": "completed",
        "operation": "offline_geometry_postprocessing_only",
        "mmg_simulations_executed": 0,
        "source_safe_water_wkb": str(geometry_path),
        "source_safe_water_wkb_sha256": _sha256(geometry_path),
        "safe_water_geometry_prebuffered": True,
        "additional_hull_buffer_applied": False,
        "max_sample_spacing_m": args.max_sample_spacing_m,
        "campaigns": campaigns,
    }
    (output_root / "geometry_metrics_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
