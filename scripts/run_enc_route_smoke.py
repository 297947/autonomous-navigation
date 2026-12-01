"""Run a real seacharts ENC-to-ENU occupancy and heading A*/Yen smoke test."""

from __future__ import annotations

import argparse
import csv
import importlib.metadata
import json
import math
from pathlib import Path
from typing import Any

import yaml

from shipnav.geospatial import (
    ENCSourceConfig,
    LocalENUFrame,
    build_navigable_geometry,
    build_occupancy_grid,
    conservative_clearance_radius_m,
    load_seacharts_enc,
    safe_water_geometry,
)
from shipnav.global_planner.diversity import edge_overlap_ratio
from shipnav.global_planner import (
    astar_heading_route,
    filter_diverse_paths,
    grid_cell_to_world,
    occupancy_grid_to_digraph,
    world_to_grid_cell,
    yen_k_heading_routes,
)


def _iter_polygons(geometry):
    if geometry is None or geometry.is_empty:
        return
    if geometry.geom_type == "Polygon":
        yield geometry
    elif hasattr(geometry, "geoms"):
        for part in geometry.geoms:
            yield from _iter_polygons(part)


def _snap_to_free_cell(grid, point, max_distance_m):
    nominal = world_to_grid_cell(
        point[0],
        point[1],
        grid.resolution_m,
        grid.origin_x_m,
        grid.origin_y_m,
    )

    def is_free(cell):
        x, y = cell
        return (
            0 <= x < grid.width_cells
            and 0 <= y < grid.height_cells
            and not grid.occupancy[y][x]
        )

    if is_free(nominal):
        center = grid_cell_to_world(
            nominal, grid.resolution_m, grid.origin_x_m, grid.origin_y_m
        )
        return nominal, math.hypot(center[0] - point[0], center[1] - point[1])

    best_cell, best_distance = None, math.inf
    for iy, row in enumerate(grid.occupancy):
        for ix, blocked in enumerate(row):
            if blocked:
                continue
            center = grid_cell_to_world(
                (ix, iy), grid.resolution_m, grid.origin_x_m, grid.origin_y_m
            )
            distance = math.hypot(center[0] - point[0], center[1] - point[1])
            if distance < best_distance:
                best_cell, best_distance = (ix, iy), distance
    if best_cell is None or best_distance > max_distance_m:
        raise ValueError(
            f"No free grid cell within {max_distance_m:g} m of endpoint {point}"
        )
    return best_cell, best_distance


def _route_length_m(graph, route):
    return sum(
        float(graph.edges[u, v]["distance_m"])
        for u, v in zip(route, route[1:])
    )


def _route_cost(graph, route):
    return sum(
        float(graph.edges[u, v]["cost"])
        for u, v in zip(route, route[1:])
    )


def _load_scenario(scenario_path: Path):
    if not scenario_path.exists():
        raise FileNotFoundError(f"COLAV scenario not found: {scenario_path}")
    scenario = yaml.safe_load(scenario_path.read_text(encoding="utf-8"))
    map_files = scenario.get("map_data_files") or []
    if not map_files:
        raise ValueError("Scenario has no map_data_files entry")
    dataset_path = Path(map_files[0]).expanduser()
    if not dataset_path.is_absolute():
        colav_root = scenario_path.resolve().parents[1]
        dataset_path = colav_root / "data" / "enc" / dataset_path
    return scenario, dataset_path


def _write_outputs(output_dir, metadata, graph, grid, frame, routes):
    from shapely.geometry import LineString, mapping

    output_dir.mkdir(parents=True, exist_ok=True)
    candidate_rows, point_rows, features = [], [], []
    for route_index, route in enumerate(routes, start=1):
        coordinates_enu = [
            grid_cell_to_world(
                cell, grid.resolution_m, grid.origin_x_m, grid.origin_y_m
            )
            for cell in route
        ]
        route_length = _route_length_m(graph, route)
        route_cost = _route_cost(graph, route)
        row = {
            "candidate_id": route_index,
            "length_m": round(route_length, 3),
            "search_cost": round(route_cost, 3),
            "node_count": len(route),
            "edge_count": max(0, len(route) - 1),
        }
        candidate_rows.append(row)
        coordinates_wgs84 = []
        for sequence, (cell, coordinate) in enumerate(zip(route, coordinates_enu)):
            easting, northing = frame.enu_to_projected(*coordinate)
            longitude, latitude, _ = frame.enu_to_geodetic(*coordinate)
            coordinates_wgs84.append((float(longitude), float(latitude)))
            point_rows.append(
                {
                    "candidate_id": route_index,
                    "sequence": sequence,
                    "grid_x": cell[0],
                    "grid_y": cell[1],
                    "east_m": round(coordinate[0], 3),
                    "north_m": round(coordinate[1], 3),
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

    with (output_dir / "route_candidates.csv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=list(candidate_rows[0]))
        writer.writeheader()
        writer.writerows(candidate_rows)
    with (output_dir / "route_points.csv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=list(point_rows[0]))
        writer.writeheader()
        writer.writerows(point_rows)
    (output_dir / "route_candidates.geojson").write_text(
        json.dumps(
            {"type": "FeatureCollection", "features": features},
            ensure_ascii=False,
            indent=2,
        ),
        encoding="utf-8",
    )
    metadata["routes"] = candidate_rows
    (output_dir / "metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )


def _plot_routes(
    output_path,
    safe_water,
    land,
    shore,
    grid,
    routes,
    start_cell,
    goal_cell,
):
    import matplotlib

    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt

    figure, axis = plt.subplots(figsize=(10, 9))
    for polygon in _iter_polygons(safe_water):
        x, y = polygon.exterior.xy
        axis.fill(x, y, color="#d9edf5", alpha=0.35, linewidth=0.4)
    for geometry in (land, shore):
        for polygon in _iter_polygons(geometry):
            x, y = polygon.exterior.xy
            axis.fill(x, y, color="#777777", alpha=0.8, linewidth=0.25)
    for index, route in enumerate(routes, start=1):
        points = [
            grid_cell_to_world(
                cell, grid.resolution_m, grid.origin_x_m, grid.origin_y_m
            )
            for cell in route
        ]
        axis.plot(
            [point[0] for point in points],
            [point[1] for point in points],
            linewidth=1.5,
            label=f"Candidate {index}",
        )
    start = grid_cell_to_world(
        start_cell, grid.resolution_m, grid.origin_x_m, grid.origin_y_m
    )
    goal = grid_cell_to_world(
        goal_cell, grid.resolution_m, grid.origin_x_m, grid.origin_y_m
    )
    axis.scatter([start[0]], [start[1]], marker="o", s=55, label="Start")
    axis.scatter([goal[0]], [goal[1]], marker="*", s=100, label="Goal")
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("East (m)")
    axis.set_ylabel("North (m)")
    axis.set_title("ENC-derived safe water and heading-constrained routes")
    axis.grid(True, alpha=0.2)
    axis.legend(loc="best", fontsize=8, ncol=2)
    axis.text(
        0.01, 0.01,
        "Data: Kartverket, Sjøkart - Dybdedata (CC BY 4.0)",
        transform=axis.transAxes, fontsize=7,
    )
    figure.tight_layout()
    figure.savefig(output_path, dpi=160)
    plt.close(figure)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenario-file",
        type=Path,
        default=Path("repos/colav-simulator/scenarios/head_on.yaml"),
    )
    parser.add_argument(
        "--output-dir", type=Path, default=Path("results/enc_route_smoke")
    )
    parser.add_argument("--draft-m", type=float, default=4.16)
    parser.add_argument("--ukc-m", type=float, default=2.0)
    parser.add_argument("--lpp-m", type=float, default=64.0)
    parser.add_argument("--beam-m", type=float, default=11.6)
    parser.add_argument("--safety-margin-m", type=float, default=25.0)
    parser.add_argument("--resolution-m", type=float, default=50.0)
    parser.add_argument("--max-snap-distance-m", type=float, default=150.0)
    parser.add_argument("--max-heading-change-deg", type=float, default=45.0)
    parser.add_argument("--k", type=int, default=10)
    parser.add_argument("--min-diverse-candidates", type=int, default=2)
    parser.add_argument("--max-overlap-ratio", type=float, default=0.85)
    args = parser.parse_args()

    numeric = (
        args.draft_m,
        args.ukc_m,
        args.lpp_m,
        args.beam_m,
        args.safety_margin_m,
        args.resolution_m,
        args.max_snap_distance_m,
        args.max_heading_change_deg,
        args.max_overlap_ratio,
    )
    if not all(math.isfinite(value) for value in numeric):
        parser.error("All numeric parameters must be finite")
    if args.draft_m <= 0 or args.ukc_m < 0:
        parser.error("Draft must be positive and UKC non-negative")
    if args.lpp_m <= 0 or args.beam_m <= 0 or args.safety_margin_m < 0:
        parser.error("Ship dimensions must be positive and safety margin non-negative")
    if args.resolution_m <= 0 or args.max_snap_distance_m <= 0:
        parser.error("Grid resolution and endpoint snap distance must be positive")
    if not 0.0 <= args.max_heading_change_deg <= 180.0:
        parser.error("Maximum heading change must be in [0, 180] degrees")
    if args.k < 1 or args.min_diverse_candidates < 1:
        parser.error("k and min-diverse-candidates must be positive")
    if not 0.0 <= args.max_overlap_ratio <= 1.0:
        parser.error("max-overlap-ratio must be in [0, 1]")

    scenario_path = args.scenario_file.expanduser().resolve()
    scenario, dataset_path = _load_scenario(scenario_path)
    utm_zone = int(scenario["utm_zone"])
    if utm_zone != 33:
        parser.error("Pinned seacharts adapter currently supports only UTM zone 33")
    origin_easting, origin_northing = map(float, scenario["map_origin_enu"])
    size_east, size_north = map(float, scenario["map_size"])

    own_ship = scenario["ship_list"][0]
    own_state = own_ship["csog_state"]
    start_utm = (float(own_state[1]), float(own_state[0]))
    waypoints = own_ship["waypoints"]
    goal_utm = (float(waypoints[1][-1]), float(waypoints[0][-1]))
    initial_heading_grid_rad = math.radians(float(own_state[3]))

    chart = load_seacharts_enc(
        ENCSourceConfig(
            dataset_path=dataset_path,
            origin_easting_m=origin_easting,
            origin_northing_m=origin_northing,
            size_east_m=size_east,
            size_north_m=size_north,
            utm_zone=utm_zone,
            source_crs="EPSG:25833",
            depth_bins_m=(10,),
        )
    )
    frame = LocalENUFrame.from_projected_origin(
        origin_easting,
        origin_northing,
        source_crs=chart.source_crs,
    )

    required_depth_m = args.draft_m + args.ukc_m
    safe_water_utm, selected_depth_bin = safe_water_geometry(
        chart.seabed_by_depth, required_depth_m
    )
    safe_water_enu = frame.transform_geometry(safe_water_utm)
    land_enu = frame.transform_geometry(chart.land_geometry)
    shore_enu = frame.transform_geometry(chart.shore_geometry)

    from shapely.geometry import LineString, Point, box

    extent_utm = box(
        origin_easting,
        origin_northing,
        origin_easting + size_east,
        origin_northing + size_north,
    )
    extent_enu = frame.transform_geometry(extent_utm)
    clearance = conservative_clearance_radius_m(
        args.lpp_m, args.beam_m, args.safety_margin_m
    )
    navigable_enu, _blocked_enu = build_navigable_geometry(
        safe_water_enu,
        land_enu,
        shore_enu,
        extent_enu,
        clearance,
    )
    grid = build_occupancy_grid(
        navigable_enu, extent_enu.bounds, args.resolution_m
    )

    start_values = frame.projected_to_enu(*start_utm)
    goal_values = frame.projected_to_enu(*goal_utm)
    start_enu = (float(start_values[0]), float(start_values[1]))
    goal_enu = (float(goal_values[0]), float(goal_values[1]))
    start_cell, start_snap_m = _snap_to_free_cell(
        grid, start_enu, args.max_snap_distance_m
    )
    goal_cell, goal_snap_m = _snap_to_free_cell(
        grid, goal_enu, args.max_snap_distance_m
    )

    # Endpoint snapping is accepted only when the original point and its
    # connector to the selected cell centre remain inside the buffered water.
    start_center = grid_cell_to_world(
        start_cell, grid.resolution_m, grid.origin_x_m, grid.origin_y_m
    )
    goal_center = grid_cell_to_world(
        goal_cell, grid.resolution_m, grid.origin_x_m, grid.origin_y_m
    )
    if not navigable_enu.covers(Point(start_enu)):
        raise RuntimeError("The requested start point is outside buffered navigable water")
    if not navigable_enu.covers(Point(goal_enu)):
        raise RuntimeError("The requested goal point is outside buffered navigable water")
    if not navigable_enu.covers(LineString([start_enu, start_center])):
        raise RuntimeError("The start-to-grid connector crosses unsafe water")
    if not navigable_enu.covers(LineString([goal_enu, goal_center])):
        raise RuntimeError("The goal-to-grid connector crosses unsafe water")

    graph = occupancy_grid_to_digraph(
        grid.occupancy,
        grid.resolution_m,
        origin_x_m=grid.origin_x_m,
        origin_y_m=grid.origin_y_m,
        connectivity=8,
        allow_diagonal_corner_cutting=False,
    )
    if start_cell not in graph or goal_cell not in graph:
        raise RuntimeError("Snapped start or goal cell is absent from the navigation graph")

    initial_heading_enu = frame.projected_heading_to_enu(
        start_utm[0], start_utm[1], initial_heading_grid_rad
    )
    heading_bins = tuple(index * (2.0 * math.pi / 16.0) for index in range(16))
    route_kwargs = {
        "initial_heading_rad": initial_heading_enu,
        "heading_bins_rad": heading_bins,
        "max_heading_change_rad": math.radians(args.max_heading_change_deg),
        "turn_penalty_per_rad": 0.0,
        "weight": "cost",
    }
    astar_path = astar_heading_route(
        graph, start_cell, goal_cell, **route_kwargs
    )
    yen_paths = yen_k_heading_routes(
        graph, start_cell, goal_cell, k=args.k, **route_kwargs
    )

    candidate_pool = []
    if len(astar_path) == len(set(astar_path)):
        candidate_pool.append(astar_path)
    candidate_pool.extend(yen_paths)
    diverse_paths = filter_diverse_paths(
        candidate_pool, max_overlap_ratio=args.max_overlap_ratio
    )[: args.k]
    if len(diverse_paths) < args.min_diverse_candidates:
        raise RuntimeError(
            f"Only {len(diverse_paths)} diverse routes found; "
            f"minimum required is {args.min_diverse_candidates}. "
            "Inspect chart coverage, endpoints, grid resolution and overlap threshold."
        )

    # A* and Yen use the same non-negative edge costs. Sort after diversity
    # filtering so the exported candidate order is deterministic even when
    # mathematically equal path costs differ by floating-point round-off.
    diverse_paths.sort(key=lambda route: _route_cost(graph, route))
    route_costs = [_route_cost(graph, route) for route in diverse_paths]
    if any(
        route_costs[index] > route_costs[index + 1] + 1e-8
        for index in range(len(route_costs) - 1)
    ):
        raise RuntimeError(
            f"Diverse candidate routes are not cost-sorted: {route_costs}"
        )

    for route in diverse_paths:
        if len(route) != len(set(route)):
            raise RuntimeError("A candidate route revisits a spatial graph node")
        line = LineString(
            [
                grid_cell_to_world(
                    cell, grid.resolution_m, grid.origin_x_m, grid.origin_y_m
                )
                for cell in route
            ]
        )
        if not navigable_enu.covers(line):
            raise RuntimeError("A candidate route segment leaves the buffered navigable area")

    pairwise_overlaps = [
        edge_overlap_ratio(diverse_paths[i], diverse_paths[j])
        for i in range(len(diverse_paths))
        for j in range(i + 1, len(diverse_paths))
    ]

    try:
        seacharts_version = importlib.metadata.version("seacharts")
    except importlib.metadata.PackageNotFoundError:
        seacharts_version = "unknown"
    metadata: dict[str, Any] = {
        "dataset_path": str(chart.dataset_path),
        "dataset_source": "Kartverket / Geonorge: Sjøkart - Dybdedata",
        "dataset_metadata_uuid": "2751aacf-5472-4850-a208-3532a51c529a",
        "dataset_license": "CC BY 4.0",
        "data_attribution": "Kartverket",
        "navigation_use": False,
        "research_simulation_only": True,
        "seacharts_version": seacharts_version,
        "seacharts_commit": "97cf289fcb0e891c53e6507ecee9827ff3b7acb1",
        "source_crs": chart.source_crs,
        "utm_zone": chart.utm_zone,
        "local_enu_origin": {
            "easting_m": origin_easting,
            "northing_m": origin_northing,
            "longitude_deg": frame.origin_longitude_deg,
            "latitude_deg": frame.origin_latitude_deg,
        },
        "extent_bounds_enu_m": list(extent_enu.bounds),
        "draft_m": args.draft_m,
        "under_keel_clearance_m": args.ukc_m,
        "required_chart_depth_m": required_depth_m,
        "selected_seabed_depth_bin_m": selected_depth_bin,
        "ship_dimensions": {
            "length_m": args.lpp_m,
            "beam_m": args.beam_m,
            "source": "KVLCC2_L64 benchmark fixture; not the thesis target ship",
        },
        "safety_margin_m": args.safety_margin_m,
        "conservative_clearance_radius_m": clearance,
        "grid_resolution_m": grid.resolution_m,
        "grid_shape_yx": [grid.height_cells, grid.width_cells],
        "grid_free_cells": grid.free_cell_count,
        "navigation_graph_nodes": graph.number_of_nodes(),
        "navigation_graph_edges": graph.number_of_edges(),
        "start_utm33_m": list(start_utm),
        "goal_utm33_m": list(goal_utm),
        "start_enu_m": list(start_enu),
        "goal_enu_m": list(goal_enu),
        "start_grid_cell": list(start_cell),
        "goal_grid_cell": list(goal_cell),
        "start_snap_distance_m": start_snap_m,
        "goal_snap_distance_m": goal_snap_m,
        "initial_heading_enu_rad": initial_heading_enu,
        "heading_bin_count": len(heading_bins),
        "max_heading_change_deg": args.max_heading_change_deg,
        "yen_k_requested": args.k,
        "diversity_max_edge_overlap_ratio": args.max_overlap_ratio,
        "diverse_route_count": len(diverse_paths),
        "navigable_geometry_file": "navigable_water_enu.wkb",
        "navigable_geometry_coordinate_frame": "local ENU metres; WGS84 origin recorded above",
        "route_diversity": {
            "pairwise_edge_overlap_min": min(pairwise_overlaps, default=0.0),
            "pairwise_edge_overlap_max": max(pairwise_overlaps, default=0.0),
            "pairwise_edge_overlap_mean": (
                sum(pairwise_overlaps) / len(pairwise_overlaps)
                if pairwise_overlaps else 0.0
            ),
        },
        "scope_notes": [
            "Depth-area polygons are chart-derived minimum-depth regions, not raw soundings.",
            "No tide, water-level, squat or dynamic UKC correction is applied.",
            "The circular hull footprint is a conservative grid buffer, not an oriented swept-hull model.",
            "Discrete heading bins do not prove continuous MMG maneuverability.",
            "The fixture is for offline research simulation and is not a navigation product.",
        ],
    }

    _write_outputs(
        args.output_dir, metadata, graph, grid, frame, diverse_paths
    )
    # Preserve the exact buffered navigable polygon for downstream continuous
    # MMG trajectory validation; WKB avoids a lossy GeoJSON CRS reinterpretation.
    (args.output_dir / "navigable_water_enu.wkb").write_bytes(navigable_enu.wkb)
    _plot_routes(
        args.output_dir / "enc_route_candidates.png",
        safe_water_enu,
        land_enu,
        shore_enu,
        grid,
        diverse_paths,
        start_cell,
        goal_cell,
    )
    print(
        json.dumps(
            {
                "status": "passed",
                "depth_bin_m": selected_depth_bin,
                "free_cells": grid.free_cell_count,
                "graph_nodes": graph.number_of_nodes(),
                "graph_edges": graph.number_of_edges(),
                "route_candidates": len(diverse_paths),
                "start_snap_m": round(start_snap_m, 3),
                "goal_snap_m": round(goal_snap_m, 3),
                "output_dir": str(args.output_dir),
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
