"""Generate a small clearance/turn-optimized route set from an archived ENC artifact.

The script reuses the original pre-buffered safe-water WKB and route metadata.
It does not re-read ENC source data or run MMG simulations.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import shutil
from pathlib import Path
from typing import Any

from shapely import from_wkb
from shapely.geometry import LineString, mapping

from shipnav.geospatial.coordinate_transform import LocalENUFrame
from shipnav.geospatial.occupancy_builder import build_occupancy_grid
from shipnav.global_planner.diversity import edge_overlap_ratio
from shipnav.global_planner.grid_graph import grid_cell_to_world
from shipnav.global_planner.route_geometry import (
    build_clearance_aware_navigation_graph,
    optimize_heading_route,
    route_geometry_metrics,
)


VARIANTS = (
    {
        "candidate_id": 11,
        "variant": "clearance_bias",
        "turn_penalty_per_rad_m": 0.0,
        "clearance_weight": 1.0,
        "target_clearance_m": 150.0,
    },
    {
        "candidate_id": 12,
        "variant": "turn_smooth_clearance",
        "turn_penalty_per_rad_m": 10.0,
        "clearance_weight": 1.0,
        "target_clearance_m": 150.0,
    },
    {
        "candidate_id": 13,
        "variant": "wide_clearance_smooth",
        "turn_penalty_per_rad_m": 100.0,
        "clearance_weight": 2.0,
        "target_clearance_m": 300.0,
    },
)


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError(f"refusing to write an empty CSV: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _nearest_heading_bin(angle: float, bins: tuple[float, ...]) -> int:
    return min(
        range(len(bins)),
        key=lambda index: abs(
            (angle - bins[index] + math.pi) % (2.0 * math.pi) - math.pi
        ),
    )


def _route_search_cost(graph, route, *, initial_heading_rad: float, turn_penalty_per_rad_m: float, heading_bins: int) -> float:
    bins = tuple(index * 2.0 * math.pi / heading_bins for index in range(heading_bins))
    previous_index = _nearest_heading_bin(initial_heading_rad, bins)
    total = 0.0
    for first, second in zip(route, route[1:]):
        first_xy = (graph.nodes[first]["x_m"], graph.nodes[first]["y_m"])
        second_xy = (graph.nodes[second]["x_m"], graph.nodes[second]["y_m"])
        course = math.atan2(second_xy[1] - first_xy[1], second_xy[0] - first_xy[0])
        next_index = _nearest_heading_bin(course, bins)
        delta = abs(
            (bins[next_index] - bins[previous_index] + math.pi)
            % (2.0 * math.pi)
            - math.pi
        )
        total += float(graph.edges[first, second]["cost"])
        total += turn_penalty_per_rad_m * delta
        previous_index = next_index
    return float(total)


def _sha256_route(route: list[tuple[int, int]]) -> str:
    payload = json.dumps(route, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def _load_source(source_dir: Path):
    required = (
        source_dir / "metadata.json",
        source_dir / "route_points.csv",
        source_dir / "navigable_water_enu.wkb",
    )
    for path in required:
        if not path.is_file():
            raise FileNotFoundError(f"required archived ENC input is missing: {path}")
    metadata = json.loads(required[0].read_text(encoding="utf-8"))
    geometry_bytes = required[2].read_bytes()
    navigable = from_wkb(geometry_bytes)
    if navigable.is_empty or not navigable.is_valid:
        raise ValueError("archived pre-buffered navigable geometry must be valid and non-empty")
    return metadata, geometry_bytes, navigable, _read_csv(required[1])


def generate_optimized_routes(source_dir: Path, output_dir: Path) -> dict[str, Any]:
    metadata, geometry_bytes, navigable, original_points = _load_source(source_dir)
    resolution = float(metadata["grid_resolution_m"])
    bounds = tuple(float(value) for value in metadata["extent_bounds_enu_m"])
    grid = build_occupancy_grid(navigable, bounds, resolution)
    graph = build_clearance_aware_navigation_graph(
        grid.occupancy,
        resolution_m=grid.resolution_m,
        origin_x_m=grid.origin_x_m,
        origin_y_m=grid.origin_y_m,
        navigable_geometry=navigable,
        target_clearance_m=150.0,
        clearance_weight=1.0,
    )
    start = tuple(int(value) for value in metadata["start_grid_cell"])
    goal = tuple(int(value) for value in metadata["goal_grid_cell"])
    initial_heading = float(metadata["initial_heading_enu_rad"])
    max_heading_change = math.radians(float(metadata["max_heading_change_deg"]))
    heading_bins = int(metadata["heading_bin_count"])

    original_by_id: dict[int, list[tuple[int, int]]] = {}
    for row in original_points:
        original_by_id.setdefault(int(row["candidate_id"]), []).append(
            (int(row["grid_x"]), int(row["grid_y"]))
        )
    for route in original_by_id.values():
        route.sort(key=lambda cell: original_points[
            next(
                index for index, row in enumerate(original_points)
                if int(row["candidate_id"]) == int(row.get("candidate_id", -1))
            )
        ]["sequence"] if False else 0)
    original_signatures = {_sha256_route(route) for route in original_by_id.values()}

    frame_data = metadata["local_enu_origin"]
    frame = LocalENUFrame(
        float(frame_data["longitude_deg"]),
        float(frame_data["latitude_deg"]),
        source_crs=metadata["source_crs"],
    )
    route_rows: list[dict[str, Any]] = []
    point_rows: list[dict[str, Any]] = []
    features: list[dict[str, Any]] = []
    route_cells_by_id: dict[int, list[tuple[int, int]]] = {}
    configs_out = []

    for config in VARIANTS:
        variant_graph = build_clearance_aware_navigation_graph(
            grid.occupancy,
            resolution_m=grid.resolution_m,
            origin_x_m=grid.origin_x_m,
            origin_y_m=grid.origin_y_m,
            navigable_geometry=navigable,
            target_clearance_m=float(config["target_clearance_m"]),
            clearance_weight=float(config["clearance_weight"]),
        )
        route_cells = optimize_heading_route(
            variant_graph,
            start,
            goal,
            initial_heading_rad=initial_heading,
            max_heading_change_rad=max_heading_change,
            turn_penalty_per_rad_m=float(config["turn_penalty_per_rad_m"]),
            heading_bins=heading_bins,
        )
        route_signature = _sha256_route(route_cells)
        if route_signature in original_signatures:
            raise RuntimeError(
                f"optimized route {config['candidate_id']} duplicates an archived route"
            )
        if any(route_cells == prior for prior in route_cells_by_id.values()):
            raise RuntimeError("optimized variants must have distinct grid-cell sequences")

        coordinates = [
            grid_cell_to_world(
                cell, grid.resolution_m, grid.origin_x_m, grid.origin_y_m
            )
            for cell in route_cells
        ]
        line = LineString(coordinates)
        if not navigable.covers(line):
            raise RuntimeError(
                f"optimized route {config['candidate_id']} leaves pre-buffered safe water"
            )
        geometry_metrics = route_geometry_metrics(
            coordinates, initial_heading_rad=initial_heading
        )
        minimum_clearance = float(line.distance(navigable.boundary))
        search_cost = _route_search_cost(
            variant_graph,
            route_cells,
            initial_heading_rad=initial_heading,
            turn_penalty_per_rad_m=float(config["turn_penalty_per_rad_m"]),
            heading_bins=heading_bins,
        )
        candidate_id = int(config["candidate_id"])
        route_cells_by_id[candidate_id] = route_cells
        row = {
            "candidate_id": candidate_id,
            "variant": config["variant"],
            "length_m": round(float(line.length), 3),
            "search_cost": round(search_cost, 3),
            "node_count": len(route_cells),
            "edge_count": len(route_cells) - 1,
            "minimum_route_boundary_clearance_m": round(minimum_clearance, 3),
            "turn_penalty_per_rad_m": config["turn_penalty_per_rad_m"],
            "clearance_weight": config["clearance_weight"],
            "target_clearance_m": config["target_clearance_m"],
            **{
                key: round(float(value), 6) if isinstance(value, float) else value
                for key, value in geometry_metrics.items()
            },
            "route_sha256": route_signature,
        }
        route_rows.append(row)
        coordinates_wgs84 = []
        for sequence, (cell, coordinate) in enumerate(zip(route_cells, coordinates, strict=True)):
            easting, northing = frame.enu_to_projected(*coordinate)
            longitude, latitude, _ = frame.enu_to_geodetic(*coordinate)
            coordinates_wgs84.append((float(longitude), float(latitude)))
            point_rows.append(
                {
                    "candidate_id": candidate_id,
                    "sequence": sequence,
                    "grid_x": cell[0],
                    "grid_y": cell[1],
                    "east_m": round(float(coordinate[0]), 3),
                    "north_m": round(float(coordinate[1]), 3),
                    "utm_easting_m": round(float(easting), 3),
                    "utm_northing_m": round(float(northing), 3),
                    "longitude_deg": round(float(longitude), 8),
                    "latitude_deg": round(float(latitude), 8),
                }
            )
        features.append(
            {
                "type": "Feature",
                "properties": row,
                "geometry": mapping(LineString(coordinates_wgs84)),
            }
        )
        configs_out.append(
            {
                **config,
                "route_sha256": route_signature,
                "minimum_route_boundary_clearance_m": minimum_clearance,
                **geometry_metrics,
            }
        )

    candidate_ids = sorted(route_cells_by_id)
    overlaps = {
        f"{first}:{second}": edge_overlap_ratio(
            route_cells_by_id[first], route_cells_by_id[second]
        )
        for index, first in enumerate(candidate_ids)
        for second in candidate_ids[index + 1 :]
    }
    output_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(output_dir / "route_candidates.csv", route_rows)
    _write_csv(output_dir / "route_points.csv", point_rows)
    (output_dir / "route_candidates.geojson").write_text(
        json.dumps(
            {"type": "FeatureCollection", "features": features},
            ensure_ascii=False,
            indent=2,
        ),
        encoding="utf-8",
    )
    (output_dir / "metadata.json").write_text(
        json.dumps(
            {
                **metadata,
                "routes": route_rows,
                "route_geometry_optimization": {
                    "source_artifact_directory": str(source_dir),
                    "source_wkb_reused": True,
                    "additional_hull_buffer_applied": False,
                    "mmg_simulations_executed": 0,
                    "candidate_ids": candidate_ids,
                    "variants": configs_out,
                    "pairwise_edge_overlap": overlaps,
                },
            },
            ensure_ascii=False,
            indent=2,
        ),
        encoding="utf-8",
    )
    (output_dir / "navigable_water_enu.wkb").write_bytes(geometry_bytes)
    manifest = {
        "status": "completed",
        "operation": "offline_clearance_and_turn_penalized_route_generation",
        "source_artifact_directory": str(source_dir),
        "source_safe_water_wkb_sha256": hashlib.sha256(geometry_bytes).hexdigest(),
        "mmg_simulations_executed": 0,
        "additional_hull_buffer_applied": False,
        "candidate_ids": candidate_ids,
        "candidate_count": len(candidate_ids),
        "variants": configs_out,
        "pairwise_edge_overlap": overlaps,
        "original_route_signatures": sorted(original_signatures),
    }
    (output_dir / "route_geometry_optimization_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-enc-dir", type=Path, required=True)
    parser.add_argument(
        "--output-dir", type=Path, default=Path("results/route_geometry_optimization")
    )
    args = parser.parse_args()
    source_dir = args.source_enc_dir.expanduser().resolve()
    output_dir = args.output_dir.expanduser().resolve()
    manifest = generate_optimized_routes(source_dir, output_dir)
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
