"""Clearance-aware and turn-penalized route-generation helpers.

These costs shape the static chart path search. They do not replace continuous
MMG route-following, swept-hull checks or operational navigation validation.
"""

from __future__ import annotations

import math
from typing import Any

from shapely.geometry import LineString

from shipnav.global_planner.grid_graph import (
    grid_cell_to_world,
    occupancy_grid_to_digraph,
)
from shipnav.global_planner.heading_graph import astar_heading_route


def clearance_risk_penalty(
    distance_m: float,
    edge_clearance_m: float,
    *,
    target_clearance_m: float,
    weight: float,
) -> float:
    """Return a non-negative distance-equivalent penalty for low-clearance edges.

    The penalty is quadratic below the target clearance and zero at/above it:
    weight * distance * ((target - clearance) / target) ** 2.
    """
    values = (distance_m, edge_clearance_m, target_clearance_m, weight)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("clearance penalty inputs must be finite")
    if distance_m < 0 or edge_clearance_m < 0 or weight < 0:
        raise ValueError("distance, clearance and weight must be non-negative")
    if target_clearance_m <= 0:
        raise ValueError("target_clearance_m must be positive")
    deficit = max(0.0, (target_clearance_m - edge_clearance_m) / target_clearance_m)
    return float(weight * distance_m * deficit * deficit)


def route_geometry_metrics(
    coordinates: list[tuple[float, float]],
    *,
    initial_heading_rad: float | None = None,
) -> dict[str, float | int]:
    """Measure route length and discrete course changes in radians/metres."""
    if len(coordinates) < 2:
        raise ValueError("route must contain at least two coordinates")
    if any(
        not math.isfinite(float(value))
        for coordinate in coordinates
        for value in coordinate
    ):
        raise ValueError("route coordinates must be finite")
    segment_lengths: list[float] = []
    courses: list[float] = []
    for first, second in zip(coordinates, coordinates[1:]):
        dx = float(second[0]) - float(first[0])
        dy = float(second[1]) - float(first[1])
        length = math.hypot(dx, dy)
        if length <= 0:
            raise ValueError("route must not contain zero-length segments")
        segment_lengths.append(length)
        courses.append(math.atan2(dy, dx))

    def angle_delta(first: float, second: float) -> float:
        return abs((second - first + math.pi) % (2.0 * math.pi) - math.pi)

    internal_turns = [
        angle_delta(first, second)
        for first, second in zip(courses, courses[1:])
    ]
    initial_change = (
        angle_delta(float(initial_heading_rad), courses[0])
        if initial_heading_rad is not None
        else 0.0
    )
    return {
        "length_m": float(sum(segment_lengths)),
        "internal_total_turn_deg": float(math.degrees(sum(internal_turns))),
        "internal_turn_count": int(sum(value > math.radians(1.0) for value in internal_turns)),
        "max_internal_turn_deg": float(
            math.degrees(max(internal_turns, default=0.0))
        ),
        "initial_heading_change_deg": float(math.degrees(initial_change)),
        "total_heading_change_including_initial_deg": float(
            math.degrees(initial_change + sum(internal_turns))
        ),
    }


def build_clearance_aware_navigation_graph(
    occupancy: list[list[bool]],
    *,
    resolution_m: float,
    origin_x_m: float,
    origin_y_m: float,
    navigable_geometry: Any,
    target_clearance_m: float,
    clearance_weight: float,
) -> Any:
    """Build a metric graph whose edge costs include safe-water boundary clearance."""
    if navigable_geometry is None or navigable_geometry.is_empty:
        raise ValueError("navigable_geometry must be non-empty")
    if not navigable_geometry.is_valid:
        raise ValueError("navigable_geometry must be valid")
    if not math.isfinite(target_clearance_m) or target_clearance_m <= 0:
        raise ValueError("target_clearance_m must be finite and positive")
    if not math.isfinite(clearance_weight) or clearance_weight < 0:
        raise ValueError("clearance_weight must be finite and non-negative")
    boundary = navigable_geometry.boundary

    def risk_cost(first_cell, second_cell) -> float:
        first = grid_cell_to_world(
            first_cell, resolution_m, origin_x_m, origin_y_m
        )
        second = grid_cell_to_world(
            second_cell, resolution_m, origin_x_m, origin_y_m
        )
        line = LineString((first, second))
        distance = float(line.length)
        clearance = float(line.distance(boundary))
        return clearance_risk_penalty(
            distance,
            clearance,
            target_clearance_m=target_clearance_m,
            weight=clearance_weight,
        )

    graph = occupancy_grid_to_digraph(
        occupancy,
        resolution_m,
        origin_x_m=origin_x_m,
        origin_y_m=origin_y_m,
        connectivity=8,
        allow_diagonal_corner_cutting=False,
        risk_cost=risk_cost,
    )
    # Exclude any edge whose straight centreline is not fully inside the
    # already-buffered safe-water geometry. This keeps the graph consistent
    # with the continuous geometry validation used after route generation.
    invalid_edges = []
    for first, second in graph.edges:
        coordinates = (
            (graph.nodes[first]["x_m"], graph.nodes[first]["y_m"]),
            (graph.nodes[second]["x_m"], graph.nodes[second]["y_m"]),
        )
        if not navigable_geometry.covers(LineString(coordinates)):
            invalid_edges.append((first, second))
    graph.remove_edges_from(invalid_edges)
    return graph


def optimize_heading_route(
    graph: Any,
    start: tuple[int, int],
    goal: tuple[int, int],
    *,
    initial_heading_rad: float,
    max_heading_change_rad: float,
    turn_penalty_per_rad_m: float,
    heading_bins: int = 16,
) -> list[tuple[int, int]]:
    """Find one loopless A* route under clearance-aware edge and turn costs."""
    if not math.isfinite(turn_penalty_per_rad_m) or turn_penalty_per_rad_m < 0:
        raise ValueError("turn_penalty_per_rad_m must be finite and non-negative")
    if heading_bins < 4:
        raise ValueError("heading_bins must be >= 4")
    bins = tuple(index * (2.0 * math.pi / heading_bins) for index in range(heading_bins))
    route = astar_heading_route(
        graph,
        start,
        goal,
        initial_heading_rad=initial_heading_rad,
        heading_bins_rad=bins,
        max_heading_change_rad=max_heading_change_rad,
        turn_penalty_per_rad=turn_penalty_per_rad_m,
        weight="cost",
    )
    if len(route) < 2 or len(route) != len(set(route)):
        raise RuntimeError("optimized heading route must be non-empty and spatially loopless")
    return route
