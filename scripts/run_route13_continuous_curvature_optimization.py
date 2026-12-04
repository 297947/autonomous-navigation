"""Create a G2 continuous-curvature version of archived ENC candidate 13.

This is an offline geometry operation. It reuses the archived pre-buffered
safe-water WKB and does not execute MMG or apply another hull buffer.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from typing import Any

from shapely import from_wkb
from shapely.geometry import LineString, mapping

from shipnav.geospatial.coordinate_transform import LocalENUFrame
from shipnav.global_planner.route_smoothing import (
    smooth_route_with_clothoids,
    validate_smoothed_route_in_safe_water,
)


def _read_candidate_route(
    points_csv: Path, candidate_id: int
) -> list[tuple[float, float]]:
    grouped: list[tuple[int, float, float]] = []
    with points_csv.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if int(row["candidate_id"]) != candidate_id:
                continue
            grouped.append(
                (
                    int(row["sequence"]),
                    float(row["east_m"]),
                    float(row["north_m"]),
                )
            )
    grouped.sort(key=lambda item: item[0])
    if len(grouped) < 2:
        raise ValueError(
            f"source candidate {candidate_id} has fewer than two route points"
        )
    if [item[0] for item in grouped] != list(range(len(grouped))):
        raise ValueError(
            f"source candidate {candidate_id} has missing or duplicate sequence indices"
        )
    coordinates = [(item[1], item[2]) for item in grouped]
    if any(
        not math.isfinite(value)
        for coordinate in coordinates
        for value in coordinate
    ):
        raise ValueError("source route contains non-finite ENU coordinates")
    return coordinates


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError(f"refusing to write an empty CSV: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _parse_positive_float_list(value: str) -> list[float]:
    try:
        values = [float(item.strip()) for item in value.split(",") if item.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            "--reference-speeds-mps must be comma-separated numbers"
        ) from exc
    if not values or any(not math.isfinite(item) or item <= 0.0 for item in values):
        raise argparse.ArgumentTypeError(
            "--reference-speeds-mps must contain finite positive values"
        )
    return values


def _angle_difference_rad(first: float, second: float) -> float:
    return (second - first + math.pi) % (2.0 * math.pi) - math.pi


def generate_continuous_curvature_candidate(
    source_enc_dir: Path,
    output_dir: Path,
    *,
    source_candidate_id: int = 13,
    candidate_id: int = 14,
    max_curvature_inv_m: float = 0.004,
    transition_length_m: float = 100.0,
    sample_spacing_m: float = 2.0,
    min_straight_length_m: float = 10.0,
    numerical_margin_m: float = 1e-3,
    reference_speeds_mps: tuple[float, ...] = (3.568, 4.2, 5.5),
    source_run_id: str = "",
) -> dict[str, Any]:
    """Generate, validate and export a smoothed route in the ENC artifact format."""
    metadata_path = source_enc_dir / "metadata.json"
    points_path = source_enc_dir / "route_points.csv"
    geometry_path = source_enc_dir / "navigable_water_enu.wkb"
    for path in (metadata_path, points_path, geometry_path):
        if not path.is_file():
            raise FileNotFoundError(f"required archived ENC input is missing: {path}")

    if source_enc_dir.resolve() == output_dir.resolve():
        raise ValueError("output directory must differ from the source ENC artifact directory")
    if source_candidate_id < 1 or candidate_id < 1:
        raise ValueError("candidate IDs must be positive integers")
    if any(
        not math.isfinite(float(speed)) or float(speed) <= 0.0
        for speed in reference_speeds_mps
    ):
        raise ValueError("reference speeds must be finite and positive")

    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    geometry_bytes = geometry_path.read_bytes()
    navigable_geometry = from_wkb(geometry_bytes)
    if navigable_geometry.is_empty or not navigable_geometry.is_valid:
        raise ValueError("archived pre-buffered safe-water geometry must be valid and non-empty")

    source_route = _read_candidate_route(points_path, source_candidate_id)
    source_line = LineString(source_route)
    if not navigable_geometry.covers(source_line):
        raise ValueError("source candidate route is not fully covered by archived safe water")
    if candidate_id == source_candidate_id:
        raise ValueError("output candidate ID must differ from source candidate ID")

    smoothed = smooth_route_with_clothoids(
        source_route,
        max_curvature_inv_m=max_curvature_inv_m,
        transition_length_m=transition_length_m,
        sample_spacing_m=sample_spacing_m,
        min_straight_length_m=min_straight_length_m,
    )
    smoothed_line = LineString(smoothed.coordinates)
    safety = validate_smoothed_route_in_safe_water(
        smoothed,
        navigable_geometry,
        numerical_margin_m=numerical_margin_m,
    )

    source_length = float(source_line.length)
    sampled_length = float(smoothed_line.length)
    design_length = float(smoothed.design_length_m)
    length_change = design_length - source_length
    max_deviation = float(smoothed_line.hausdorff_distance(source_line))
    initial_heading = float(metadata["initial_heading_enu_rad"])
    initial_heading_error_deg = math.degrees(
        abs(_angle_difference_rad(initial_heading, smoothed.headings_rad[0]))
    )
    max_heading_step_deg = max(
        (
            math.degrees(
                abs(_angle_difference_rad(first, second))
            )
            for first, second in zip(
                smoothed.headings_rad, smoothed.headings_rad[1:]
            )
        ),
        default=0.0,
    )

    speed_metrics: list[dict[str, float]] = []
    for speed in reference_speeds_mps:
        speed_value = float(speed)
        speed_metrics.append(
            {
                "speed_mps": speed_value,
                "max_yaw_rate_radps": (
                    speed_value * smoothed.max_abs_curvature_inv_m
                ),
                "max_lateral_acceleration_mps2": (
                    speed_value
                    * speed_value
                    * smoothed.max_abs_curvature_inv_m
                ),
                "max_yaw_acceleration_radps2": (
                    speed_value
                    * speed_value
                    * smoothed.max_abs_curvature_rate_inv_m2
                ),
            }
        )

    candidate_row: dict[str, Any] = {
        "candidate_id": candidate_id,
        "parent_candidate_id": source_candidate_id,
        "variant": "symmetric_clothoid_arc_clothoid",
        "length_m": round(design_length, 6),
        "sampled_polyline_length_m": round(sampled_length, 6),
        "source_length_m": round(source_length, 6),
        "length_change_m": round(length_change, 6),
        "length_change_percent": round(
            100.0 * length_change / source_length, 6
        ),
        "point_count": len(smoothed.coordinates),
        "corner_count": len(smoothed.turn_angles_rad),
        "total_absolute_turn_deg": round(
            sum(abs(value) for value in smoothed.turn_angles_rad)
            * 180.0
            / math.pi,
            6,
        ),
        "max_abs_curvature_inv_m": round(
            smoothed.max_abs_curvature_inv_m, 9
        ),
        "minimum_turn_radius_m": (
            round(1.0 / smoothed.max_abs_curvature_inv_m, 6)
            if smoothed.max_abs_curvature_inv_m > 0.0
            else ""
        ),
        "max_abs_curvature_rate_inv_m2": round(
            smoothed.max_abs_curvature_rate_inv_m2, 12
        ),
        "transition_length_m": transition_length_m,
        "sample_spacing_m": sample_spacing_m,
        "max_chord_error_bound_m": round(
            smoothed.max_chord_error_m, 9
        ),
        "sampled_minimum_boundary_clearance_m": round(
            float(safety["sampled_minimum_boundary_clearance_m"]), 6
        ),
        "conservative_minimum_boundary_clearance_m": round(
            float(safety["conservative_minimum_boundary_clearance_m"]), 6
        ),
        "conservative_envelope_covered": bool(
            safety["safe_water_covered"]
        ),
        "max_deviation_from_source_route_m": round(max_deviation, 6),
        "initial_heading_error_deg": round(initial_heading_error_deg, 6),
        "max_heading_step_deg": round(max_heading_step_deg, 6),
    }

    frame_data = metadata["local_enu_origin"]
    frame = LocalENUFrame(
        float(frame_data["longitude_deg"]),
        float(frame_data["latitude_deg"]),
        source_crs=metadata["source_crs"],
    )
    point_rows = [
        {
            "candidate_id": candidate_id,
            "sequence": sequence,
            "east_m": round(coordinate[0], 6),
            "north_m": round(coordinate[1], 6),
            "arc_length_m": round(smoothed.arc_lengths_m[sequence], 6),
            "heading_enu_rad": round(smoothed.headings_rad[sequence], 9),
            "curvature_inv_m": round(
                smoothed.curvature_inv_m[sequence], 12
            ),
            "curvature_rate_inv_m2": round(
                smoothed.curvature_rate_inv_m2[sequence], 12
            ),
        }
        for sequence, coordinate in enumerate(smoothed.coordinates)
    ]
    for point_row, (east_m, north_m) in zip(
        point_rows, smoothed.coordinates, strict=True
    ):
        utm_easting_m, utm_northing_m = frame.enu_to_projected(
            east_m, north_m
        )
        longitude, latitude, _height = frame.enu_to_geodetic(
            east_m, north_m
        )
        point_row.update(
            {
                "grid_x": "",
                "grid_y": "",
                "utm_easting_m": round(float(utm_easting_m), 3),
                "utm_northing_m": round(float(utm_northing_m), 3),
                "longitude_deg": round(float(longitude), 9),
                "latitude_deg": round(float(latitude), 9),
            }
        )

    coordinates_wgs84 = []
    for east_m, north_m in smoothed.coordinates:
        longitude, latitude, _height = frame.enu_to_geodetic(
            east_m, north_m
        )
        coordinates_wgs84.append([float(longitude), float(latitude)])
    feature = {
        "type": "Feature",
        "properties": candidate_row,
        "geometry": mapping(LineString(coordinates_wgs84)),
    }

    source_route_payload = json.dumps(
        [[round(x, 9), round(y, 9)] for x, y in source_route],
        separators=(",", ":"),
    ).encode("utf-8")
    smoothed_route_payload = json.dumps(
        [[round(x, 9), round(y, 9)] for x, y in smoothed.coordinates],
        separators=(",", ":"),
    ).encode("utf-8")
    source_route_sha256 = hashlib.sha256(source_route_payload).hexdigest()
    smoothed_route_sha256 = hashlib.sha256(smoothed_route_payload).hexdigest()
    safe_water_sha256 = hashlib.sha256(geometry_bytes).hexdigest()

    candidate_row.update(
        {
            "search_cost": round(design_length, 6),
            "node_count": len(smoothed.coordinates),
            "edge_count": len(smoothed.coordinates) - 1,
            "minimum_route_boundary_clearance_m": round(
                float(safety["sampled_minimum_boundary_clearance_m"]), 6
            ),
            "internal_total_turn_deg": candidate_row["total_absolute_turn_deg"],
            "internal_turn_count": candidate_row["corner_count"],
            "max_internal_turn_deg": round(
                max(
                    (abs(math.degrees(value)) for value in smoothed.turn_angles_rad),
                    default=0.0,
                ),
                6,
            ),
            "total_heading_change_including_initial_deg": round(
                initial_heading_error_deg
                + candidate_row["total_absolute_turn_deg"],
                6,
            ),
            "route_sha256": smoothed_route_sha256,
            "generation_objective_cost": round(design_length, 6),
        }
    )

    output_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(output_dir / "route_candidates.csv", [candidate_row])
    _write_csv(output_dir / "route_points.csv", point_rows)
    (output_dir / "route_candidates.geojson").write_text(
        json.dumps(
            {"type": "FeatureCollection", "features": [feature]},
            ensure_ascii=False,
            indent=2,
        ),
        encoding="utf-8",
    )
    (output_dir / "navigable_water_enu.wkb").write_bytes(geometry_bytes)

    smoothing_metadata = {
        "status": "completed",
        "method": "symmetric_clothoid_arc_clothoid",
        "geometric_continuity": (
            "G2: position, tangent and curvature are continuous; "
            "curvature rate is piecewise bounded and may jump at ramp boundaries"
        ),
        "source_candidate_id": source_candidate_id,
        "candidate_id": candidate_id,
        "source_run_id": source_run_id or None,
        "source_route_sha256": source_route_sha256,
        "smoothed_route_sha256": smoothed_route_sha256,
        "source_safe_water_wkb_sha256": safe_water_sha256,
        "parameters": {
            "max_curvature_inv_m": max_curvature_inv_m,
            "minimum_turn_radius_m": 1.0 / max_curvature_inv_m,
            "transition_length_m": transition_length_m,
            "sample_spacing_m": sample_spacing_m,
            "min_straight_length_m": min_straight_length_m,
            "numerical_margin_m": numerical_margin_m,
        },
        "geometry_validation": safety,
        "additional_hull_buffer_applied": False,
        "source_safe_water_geometry_reused": True,
        "source_enc_reprocessed": False,
        "mmg_simulations_executed": 0,
        "source_length_m": source_length,
        "design_length_m": design_length,
        "sampled_polyline_length_m": sampled_length,
        "max_deviation_from_source_route_m": max_deviation,
        "initial_heading_error_deg": initial_heading_error_deg,
        "reference_speed_kinematic_proxies": speed_metrics,
        "candidate_summary": candidate_row,
    }
    metadata["route_geometry_smoothing"] = smoothing_metadata
    (output_dir / "metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    manifest = {
        "status": "completed",
        "operation": "offline_candidate13_g2_continuous_curvature_smoothing",
        "source_candidate_id": source_candidate_id,
        "candidate_id": candidate_id,
        "source_run_id": source_run_id or None,
        "source_route_sha256": source_route_sha256,
        "smoothed_route_sha256": smoothed_route_sha256,
        "source_safe_water_wkb_sha256": safe_water_sha256,
        "source_route_length_m": source_length,
        "smoothed_design_length_m": design_length,
        "smoothed_sampled_polyline_length_m": sampled_length,
        "length_change_m": length_change,
        "max_deviation_from_source_route_m": max_deviation,
        "corner_count": len(smoothed.turn_angles_rad),
        "turn_angles_deg": [
            math.degrees(value) for value in smoothed.turn_angles_rad
        ],
        "setbacks_m": list(smoothed.setbacks_m),
        "max_abs_curvature_inv_m": smoothed.max_abs_curvature_inv_m,
        "minimum_turn_radius_m": (
            1.0 / smoothed.max_abs_curvature_inv_m
            if smoothed.max_abs_curvature_inv_m > 0.0
            else None
        ),
        "max_abs_curvature_rate_inv_m2": (
            smoothed.max_abs_curvature_rate_inv_m2
        ),
        "max_chord_error_bound_m": smoothed.max_chord_error_m,
        "geometry_validation": safety,
        "additional_hull_buffer_applied": False,
        "mmg_simulations_executed": 0,
        "reference_speed_kinematic_proxies": speed_metrics,
        "candidate_summary": candidate_row,
    }
    (output_dir / "route13_continuous_curvature_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    report_lines = [
        "# Candidate 13 continuous-curvature geometry optimization",
        "",
        f"- Source candidate: {source_candidate_id}",
        f"- New candidate: {candidate_id}",
        f"- Method: symmetric clothoid–circular-arc–clothoid fillets",
        f"- Source run: {source_run_id or 'not supplied'}",
        f"- Source route length: {source_length:.3f} m",
        f"- Smoothed design length: {design_length:.3f} m",
        f"- Length change: {length_change:.3f} m ({candidate_row['length_change_percent']:.3f}%)",
        f"- Maximum deviation from source route: {max_deviation:.3f} m",
        f"- Turn count: {len(smoothed.turn_angles_rad)}",
        f"- Maximum curvature: {smoothed.max_abs_curvature_inv_m:.6f} 1/m",
        f"- Minimum turn radius: {1.0 / max_curvature_inv_m:.1f} m",
        f"- Maximum curvature rate: {smoothed.max_abs_curvature_rate_inv_m2:.8f} 1/m²",
        (
            "- Conservative minimum safe-water clearance: "
            f"{float(safety['conservative_minimum_boundary_clearance_m']):.3f} m"
        ),
        f"- Conservative safe-water envelope covered: {safety['safe_water_covered']}",
        "- Additional hull buffer: not applied; source WKB already contains the KVLCC2_L64 buffer",
        "- MMG simulations in this geometry workflow: 0",
        "",
        "## Kinematic curvature proxies",
        "",
        (
            "| Speed (m/s) | Yaw rate (rad/s) | Lateral acceleration "
            "(m/s²) | Yaw acceleration (rad/s²) |"
        ),
        "|---:|---:|---:|---:|",
    ]
    for item in speed_metrics:
        report_lines.append(
            "| "
            f"{item['speed_mps']:.3f} | "
            f"{item['max_yaw_rate_radps']:.6f} | "
            f"{item['max_lateral_acceleration_mps2']:.6f} | "
            f"{item['max_yaw_acceleration_radps2']:.6f} |"
        )
    report_lines.extend(
        [
            "",
            "These are constant-speed kinematic proxies derived from the chosen "
            "curvature envelope, not identified KVLCC2 or thesis target-vessel "
            "dynamic limits. The route remains a candidate until the real MMG "
            "route-following screen is completed.",
            "",
        ]
    )
    (output_dir / "route13_continuous_curvature_report.md").write_text(
        "\n".join(report_lines),
        encoding="utf-8",
    )
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-enc-dir", type=Path, required=True)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("results/route13_continuous_curvature"),
    )
    parser.add_argument("--source-candidate-id", type=int, default=13)
    parser.add_argument("--candidate-id", type=int, default=14)
    parser.add_argument("--source-run-id", default="")
    parser.add_argument("--max-curvature-inv-m", type=float, default=0.004)
    parser.add_argument("--transition-length-m", type=float, default=100.0)
    parser.add_argument("--sample-spacing-m", type=float, default=2.0)
    parser.add_argument("--min-straight-length-m", type=float, default=10.0)
    parser.add_argument("--numerical-margin-m", type=float, default=1e-3)
    parser.add_argument(
        "--reference-speeds-mps",
        default="3.568,4.2,5.5",
    )
    args = parser.parse_args()

    numeric = (
        args.max_curvature_inv_m,
        args.transition_length_m,
        args.sample_spacing_m,
        args.min_straight_length_m,
        args.numerical_margin_m,
    )
    if not all(math.isfinite(value) for value in numeric):
        parser.error("all numeric inputs must be finite")
    if (
        args.max_curvature_inv_m <= 0.0
        or args.transition_length_m <= 0.0
        or args.sample_spacing_m <= 0.0
        or args.min_straight_length_m < 0.0
        or args.numerical_margin_m < 0.0
    ):
        parser.error("invalid smoothing or validation bounds")
    try:
        reference_speeds = _parse_positive_float_list(
            args.reference_speeds_mps
        )
        manifest = generate_continuous_curvature_candidate(
            args.source_enc_dir.expanduser().resolve(),
            args.output_dir.expanduser().resolve(),
            source_candidate_id=args.source_candidate_id,
            candidate_id=args.candidate_id,
            max_curvature_inv_m=args.max_curvature_inv_m,
            transition_length_m=args.transition_length_m,
            sample_spacing_m=args.sample_spacing_m,
            min_straight_length_m=args.min_straight_length_m,
            numerical_margin_m=args.numerical_margin_m,
            reference_speeds_mps=tuple(reference_speeds),
            source_run_id=args.source_run_id,
        )
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
